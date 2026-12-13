#!/usr/bin/env python3
import os
import time
import queue
import threading
from std_msgs.msg import Bool, String

import rclpy
from rclpy.node import Node
import socketio

from geometry_msgs.msg import Twist

class QuizSocketBridge(Node):
    """
    QuizSocketBridge: ontvangt socket.io events van de Pi/webapp en vertaalt
    relevante events naar ROS topics / callbacks.

    - Zet 'drive' socket events om naar geometry_msgs/Twist op /gui_cmd_vel.
    - Verwerkt alle socket callbacks thread-safe via een interne queue.
    - Roept state_manager_callback(event, data) aan in de ROS-thread.
    - shutdown() doet socket disconnect + thread join (vernietigt node niet).
    - destroy() vernietigt de ROS node (roep dit aan nadat executor.remove_node(node) is gedaan).
    """

    def __init__(self, state_manager_callback, server_url: str | None = None):
        super().__init__("quiz_socket_bridge")

        self.state_manager_callback = state_manager_callback

        # Manual drive state
        self.last_drive_cmd_time = 0.0
        self.is_moving = False
        self.admin_panel_open = False
        self.is_admin_login_open = False
        self.robot_reboot_lock = True
        self.manual_drive_db_updated = False

        # Publisher voor manuele besturing (GUI)
        self.gui_cmd_vel_pub = self.create_publisher(Twist, '/gui_cmd_vel', 10)
        self.create_subscription(
            Bool,
            "/IsRobotActive",
            self._on_robot_active_status,
            10,
        )
        self.create_subscription(String, "/screen_command", self._on_ros_screen_command, 10)
        self.create_subscription(
            String,
            "/bump_status",
            self._on_bump_status,
            10,
        )

        # Queue voor thread-safe event verwerking (socket thread -> ROS thread)
        self._event_queue: "queue.Queue[tuple[str, object]]" = queue.Queue()

        # Timer om queue te verwerken en drive timeout te checken (ROS-thread)
        self._timer = self.create_timer(0.1, self._on_timer)

        # Socket.IO client (callbacks draaien in socket thread)
        self.sio = socketio.Client(reconnection=True, reconnection_attempts=0)

        # Run-flag voor nette shutdown
        self._running = True
        self._stop_event = threading.Event()
        self._last_active_sent = None

        # Socket thread handle
        self._sio_thread: threading.Thread | None = None

        # Server URL configuratie
        if server_url is None:
            server_url = os.environ.get("QUIZ_SERVER_URL", "http://10.0.0.11:80")
        self._server_url = server_url

        # Bind socket events: push events naar queue (thread-safe)
        self._bind_socket_events()

        # Start socket.io connect in aparte thread
        self._sio_thread = threading.Thread(target=self._start_socketio, daemon=True)
        self._sio_thread.start()

        self.get_logger().info(f"QuizSocketBridge gestart, probeert te verbinden met {self._server_url}")

    # -----------------------------
    # Socket event binding (socket thread)
    # -----------------------------
    def _bind_socket_events(self):
        # connect / disconnect (VEILIG: Lambda's om thread deadlocks te voorkomen)
        self.sio.on('connect', lambda *args: self._enqueue_event("connect", None))
        self.sio.on('disconnect', lambda *args: self._enqueue_event("disconnect", None))

        # quiz events
        self.sio.on('quiz-finished', lambda data=None: self._enqueue_event("quiz_finished", data))
        self.sio.on('quiz_inactive', lambda data=None: self._enqueue_event("quiz_inactive", data))
        self.sio.on('drive_to_quiz_location', lambda data=None: self._enqueue_event("drive_to_quiz_location", data))

        # screen requests
        self.sio.on('robot-askScreen', lambda data=None: self._enqueue_event("screen_request", data))
        self.sio.on('robot-undock-warning-dismiss', self._on_undock_warning_dismiss)

        # robot active button
        self.sio.on('robot-askIsActive', lambda data=None: self._enqueue_event("ask_is_active", data))
        self.sio.on('robot-activeButtonToggled', lambda data=None: self._enqueue_event("active_button_toggled", data))

        # admin / safety
        self.sio.on('robot-stop-for-x-time', lambda data=None: self._enqueue_event("temporary_stop", data))
        self.sio.on('robot-quiz-options-pause', lambda data=None: self._enqueue_event("quiz_options_pause", data))
        self.sio.on('robot-visitor-no-response', lambda data=None: self._enqueue_event("visitor_no_response", data))
        self.sio.on('login_canceled', lambda data=None: self._enqueue_event("admin_login_closed", data))
        self.sio.on('admin-panel-open', lambda data=None: self._enqueue_event("admin_open", data))
        self.sio.on('admin-panel-closed', lambda data=None: self._enqueue_event("admin_closed", data))
        self.sio.on('robot-login-open', lambda data=None: self._enqueue_event("robot_login_open", data))
        self.sio.on('robot-login-closed', lambda data=None: self._enqueue_event("robot_login_closed", data))
        self.sio.on('robot-screen-state', lambda data=None: self._enqueue_event("robot_screen_state", data))

        # battery
        self.sio.on('robot-get-battery-percentage', lambda data=None: self._enqueue_event("battery_request", data))

        # manual drive (belangrijk)
        self.sio.on('drive', lambda data=None: self._enqueue_event("drive", data))

        # time sync
        self.sio.on('time-updated', lambda data=None: self._enqueue_event("time_updated", data))
        
    def _on_socket_connect(self, *args):
        """Wordt aangeroepen in de socket-thread zodra de connectie slaagt."""
        try:
            self.get_logger().info("Socket verbonden! Identificatie 'orin-nano-robot' verzenden naar Pi...")
            self.sio.emit("identification", "orin-nano-robot")
        except Exception as e:
            try:
                self.get_logger().error(f"Fout bij verzenden identificatie naar Pi: {e}")
            except Exception:
                print(f"Fout bij verzenden identificatie naar Pi: {e}")
        
        # Voeg het connect-event toe aan de queue zodat de ROS-thread hiervan weet
        self._enqueue_event("connect", None)    
    # -----------------------------
    # Start socket.io client (in aparte thread)
    # -----------------------------
    def _start_socketio(self):
        while not self._stop_event.is_set():
            try:
                self.sio.connect(self._server_url, wait=True, transports=['websocket'])
            except socketio.exceptions.ConnectionError as e:
                if self._stop_event.is_set():
                    return
                self._enqueue_event("connect_error", {"error": str(e)})
                self.get_logger().error(
                    f"Socket.IO connect faalde: {e}; nieuwe poging over 5 seconden."
                )
                self._stop_event.wait(5.0)
                continue

            if self._stop_event.is_set():
                self.sio.disconnect()
            else:
                self.get_logger().info("Socket.IO connectie gestart (background thread).")
            return

    # -----------------------------
    # Queue helper (thread-safe)
    # -----------------------------
    def _on_undock_warning_dismiss(self, warning_id):
        # De socketthread bevestigt pas nadat de ROS-thread de status heeft verwerkt.
        completed = threading.Event()
        result = {}
        self._enqueue_event("undock_warning_dismiss", (warning_id, completed, result))
        if not completed.wait(2.0):
            self.get_logger().error("Bevestiging sluiten vertrekwaarschuwing verlopen.")
            return {"dismissed": False}
        return {"dismissed": result.get("dismissed", False)}

    def _enqueue_event(self, event_name: str, data):
        try:
            self._event_queue.put_nowait((event_name, data))
        except Exception:
            try:
                self.get_logger().warn(f"Event queue vol, drop event: {event_name}")
            except Exception:
                print(f"Event queue vol, drop event: {event_name}")

    # -----------------------------
    # Timer callback (ROS-thread): verwerk queue en drive timeout
    # -----------------------------
    def _on_timer(self):
        if not self._running:
            return

        # Verwerk alle events in queue
        while True:
            try:
                event_name, data = self._event_queue.get_nowait()
            except queue.Empty:
                break

            try:
                if event_name == "drive":
                    self._process_drive_event(data)
                elif event_name == "admin_open":
                    self.admin_open(data)
                    self._safe_state_callback("admin_open", data)
                elif event_name == "admin_closed":
                    self.admin_closed(data)
                    self._safe_state_callback("admin_closed", data)
                elif event_name == "admin_login_open":
                    self.admin_login_open(data)
                    self._safe_state_callback("admin_login_open", data)
                elif event_name == "temporary_stop":
                    self._safe_state_callback("temporary_stop", data)
                elif event_name == "admin_login_closed":
                    self.admin_login_closed(data)
                    self._safe_state_callback("admin_login_closed", data)
                elif event_name == "robot_login_open":
                    self.admin_login_open(data)
                    self._safe_state_callback("robot_login_open", data)
                elif event_name == "robot_login_closed":
                    self.admin_login_closed(data)
                    self._safe_state_callback("robot_login_closed", data)
                elif event_name == "robot_screen_state":
                    if (
                        isinstance(data, dict)
                        and isinstance(data.get("adminOpen"), bool)
                        and isinstance(data.get("adminLoginOpen"), bool)
                        and isinstance(data.get("robotRebootLock"), bool)
                    ):
                        self.admin_panel_open = data["adminOpen"]
                        self.is_admin_login_open = (
                            data["adminLoginOpen"] and not self.admin_panel_open
                        )
                        self.robot_reboot_lock = data["robotRebootLock"]
                    self._safe_state_callback("robot_screen_state", data)
                elif event_name == "connect":
                    self.get_logger().info("Socket verbonden (event). Identificatie 'orin-nano-robot' verzenden...")
                    # VEILIGE IDENTIFICATIE: Vanuit de vrije ROS-thread
                    if self.sio.connected:
                        self.sio.emit("identification", "orin-nano-robot")
                        self._safe_state_callback("ask_is_active", self)
                    self._safe_state_callback("connect", data)
                elif event_name == "disconnect":
                    self._last_active_sent = None
                    self.get_logger().info("Socket verbroken (event).")
                    self._safe_state_callback("disconnect", data)
                elif event_name == "connect_error":
                    self.get_logger().error(f"Socket connect error: {data}")
                elif event_name == "undock_warning_dismiss":
                    warning_id, completed, result = data
                    try:
                        result["dismissed"] = self._safe_state_callback(
                            "undock_warning_dismiss", warning_id
                        ) is True
                    finally:
                        completed.set()
                elif event_name == "ask_is_active":
                    self._safe_state_callback("ask_is_active", self)
                elif event_name == "active_button_toggled":
                    self._safe_state_callback("active_button_toggled", (data, self))
                elif event_name == "battery_request":
                    self.get_logger().info("🔋 Pi vraagt batterijspanning op via queue...")
                    self._safe_state_callback("battery_request", data)
                else:
                    self._safe_state_callback(event_name, data)
            except Exception as e:
                self.get_logger().error(f"Fout bij verwerken event '{event_name}': {e}")
       
      
        # Drive timeout: stop als geen nieuw commando binnen 0.3s
        try:
            if self.is_moving and (time.time() - self.last_drive_cmd_time > 0.3):
                self.get_logger().info("Manual drive stopped (timeout).")
                stop_msg = Twist()
                self.gui_cmd_vel_pub.publish(stop_msg)
                self.is_moving = False
        except Exception as e:
            self.get_logger().error(f"Fout bij drive timeout handling: {e}")

    # -----------------------------
    # UITGAANDE SCHERMWISSELS EN DATA NAAR PI    (Hier luisteren we naar het ROS topic /screen_command
    # -----------------------------
    def _on_ros_screen_command(self, msg: String):
        raw_data = msg.data
        if not raw_data or raw_data == "None":
            return
            
        try:
            if self.sio.connected:
                # Het waarschuwings-ID reist als payload mee, niet als eventnaam.
                if raw_data.startswith("robot-error-undock:"):
                    self.sio.emit("robot-error-undock", raw_data.split(":", 1)[1])
                elif raw_data.startswith("BATTERY_PULSE:"):
                    parts = raw_data.split(":")
                    bat_ok_str = parts[1]
                    voltage_value = round(float(parts[2]), 2)
                    
                    # 1. Stuur de traditionele OK status string (Behouden voor andere sub-apps)
                    #self.sio.emit("BATTERY", bat_ok_str)
                    
                    # 2. EXACTE PAYLOAD DIE DE WEBAPP ZOEKT (Gecorrigeerd op basis van je log!)
                    payload = {
                        "battery": voltage_value,   # De live spanning (bijv. 23.74) waar de app naar zoekt!
                        "batteryLow": 21,           # De ondergrens die de app gebruikt
                        "batteryHigh": 23           # De bovengrens die de app gebruikt
                    }
                    
                    self.sio.emit("robot-update-battery-percentage", payload)
                    self.get_logger().info(f"🔋 [SUCCES] Batterijdata exact volgens Pi-formaat verzonden: {voltage_value}V")
                    self.get_logger().info(f"🔋 [SUCCES] Batterijdata exact volgens Pi-formaat verzonden -> Payload: {payload}")
                
                else:
                    # Alle reguliere schermen (zoals robot-startup) blijven intact
                    self.sio.emit(raw_data)
                    self.get_logger().info(f" Socket.IO event afgevuurd naar Pi: 🚀 {raw_data}")
            else:
                self.get_logger().warn(f"Kan event '{raw_data}' niet sturen: Socket niet verbonden.")
        except Exception as e:
            self.get_logger().error(f"Fout bij verzenden Socket.IO event naar Pi: {e}")
            
    def _on_bump_status(self, msg: String) -> None:
        if not self.sio.connected:
            return

        try:
            self.sio.emit("robot-bumper-status", {"msg": msg.data})
        except Exception as e:
            self.get_logger().error(
                f"Fout bij doorsturen bumperstatus naar Pi: {e}"
            )

    def _on_robot_active_status(self, msg: Bool) -> None:
        # /IsRobotActive komt ~10 Hz binnen; de Pi (projector) alleen bij wijziging.
        if msg.data == self._last_active_sent:
            return
        self._last_active_sent = msg.data
        self.send_active_status_to_pi(msg.data)

    # -----------------------------
    # Veilige wrapper voor state_manager_callback (ROS-thread)
    # -----------------------------
    def _safe_state_callback(self, event_name: str, data):
        try:
            if callable(self.state_manager_callback):
                return self.state_manager_callback(event_name, data)
        except Exception as e:
            self.get_logger().error(f"state_manager_callback fout voor '{event_name}': {e}")

    # ============================================================
    # MANUAL DRIVE (verwerkt in ROS-thread)
    # ============================================================
    def _process_drive_event(self, data):
        if not data or not isinstance(data, dict):
            return
            
        direction = data.get('direction', 'stop')
        raw_speed = data.get('speed', 0.0)
        
        try:
            speed = float(raw_speed)
        except Exception:
            speed = 0.0
            
        speed = max(0.0, min(3.0, speed))
        self.last_drive_cmd_time = time.time()
        self.is_moving = True
        msg = Twist()
        
        # Handmatig rijden hangt enkel af van het open adminpaneel, niet van
        # robotstatus of reboot-lock (die blokkeren alleen autonoom werk).
        if not self.admin_panel_open or self.is_admin_login_open:
            try:
                self.gui_cmd_vel_pub.publish(msg)
            except Exception as e:
                self.get_logger().error(f"Publish admin stop failed: {e}")
            return

        lin_scale = 0.15
        ang_scale = 0.15
        if direction == 'forward':
            msg.linear.x = lin_scale * speed
        elif direction == 'backward':
            msg.linear.x = -lin_scale * speed
        elif direction == 'left':
            msg.linear.y = -lin_scale * speed
        elif direction == 'right':
            msg.linear.y = lin_scale * speed
        elif direction == 'cw':
            msg.angular.z = -ang_scale * speed
        elif direction == 'ccw':
            msg.angular.z = ang_scale * speed
        else:
            msg = Twist()
            
        try:
            self.gui_cmd_vel_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Publish gui_cmd_vel failed: {e}")
            return

        if msg.linear.x or msg.linear.y or msg.angular.z:
            self._safe_state_callback("manual_drive_activity", None)

    # ============================================================
    # ADMIN PANEL EVENTS (ROS-thread) (GEFIXT VOOR NAAMCONFLICT)
    # ============================================================
    def admin_open(self, data=None):
        self.admin_panel_open = True
        try:
            self.gui_cmd_vel_pub.publish(Twist())
        except Exception as e:
            self.get_logger().error(f"Publish admin stop failed: {e}")

    def admin_closed(self, data=None):
        self.admin_panel_open = False

    def admin_login_open(self, data=None):
        # GEWIJZIGD: We gebruiken nu een unieke variablename om de functie niet te overschrijven!
        self.is_admin_login_open = True
        try:
            self.gui_cmd_vel_pub.publish(Twist())
        except Exception as e:
            self.get_logger().error(f"Publish login stop failed: {e}")

    def admin_login_closed(self, data=None):
        self.is_admin_login_open = False

    # ============================================================
    # Shutdown / cleanup
    # ============================================================
    def shutdown(self, join_timeout: float = 1.0):
        self._running = False
        self._stop_event.set()
        try:
            if hasattr(self, 'sio') and self.sio is not None and getattr(self.sio, "connected", False):
                self.sio.disconnect()
        except Exception as e:
            print(f"Fout tijdens socket disconnect check: {e}")
            
        try:
            if self._sio_thread is not None and self._sio_thread.is_alive():
                self._sio_thread.join(timeout=join_timeout)
        except Exception as e:
            print(f"Fout bij join socket thread: {e}")

    def destroy(self):
        try:
            self.destroy_node()
        except Exception:
            pass

    # -----------------------------
    # STATUS TERUGSTUREN NAAR PI
    # -----------------------------
    def send_active_status_to_pi(self, is_active: bool):
        try:
            if self.sio.connected:
                self.sio.emit('robot-isActive', bool(is_active))
        except Exception as e:
            self.get_logger().error(f"Fout bij verzenden actieve status naar Pi: {e}")


# -----------------------------
# main
# -----------------------------
def main(args=None):
    rclpy.init(args=args)
    
    from robot_state_manager import RobotStateManager
    state_manager = RobotStateManager()
    
    bridge = QuizSocketBridge(state_manager.handle_socket_event)
    
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(state_manager)
    executor.add_node(bridge)
    
    try:
        executor.spin()
    finally:
        try:
            executor.remove_node(bridge)
        except Exception:
            pass
            
        try:
            bridge.shutdown()
        except Exception as e:
            print(f"bridge.shutdown() faalde: {e}")
            
        try:
            bridge.destroy()
        except Exception as e:
            print(f"bridge.destroy() faalde: {e}")
            
        try:
            executor.shutdown()
        except Exception:
            pass
            
        rclpy.shutdown()

if __name__ == "__main__":
    main()
