import ast
from pathlib import Path
import queue
import threading
from threading import Event, Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call


class SocketConnectionError(Exception):
    pass


source = Path(__file__).resolve().parents[1] / "scripts" / "quiz_socket_bridge.py"
tree = ast.parse(source.read_text())
bridge_class = next(
    item for item in tree.body
    if isinstance(item, ast.ClassDef) and item.name == "QuizSocketBridge"
)
module = ast.Module(
    body=[
        ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0),
        bridge_class,
    ],
    type_ignores=[],
)
namespace = {
    "Node": object,
    "queue": queue,
    "threading": threading,
    "time": time,
    "socketio": SimpleNamespace(exceptions=SimpleNamespace(ConnectionError=SocketConnectionError)),
}
exec(compile(ast.fix_missing_locations(module), str(source), "exec"), namespace)
QuizSocketBridge = namespace["QuizSocketBridge"]


class SocketBridgeReconnectTest(unittest.TestCase):
    def setUp(self):
        self.bridge = QuizSocketBridge.__new__(QuizSocketBridge)
        self.bridge._server_url = "http://10.0.0.11:80"
        self.bridge._stop_event = Event()
        self.bridge._running = True
        self.bridge._sio_thread = None
        self.bridge.sio = Mock()
        self.bridge.sio.connected = False
        self.bridge.get_logger = Mock(return_value=Mock())
        self.bridge._enqueue_event = Mock()

    def test_retries_failed_initial_connection_until_success(self):
        self.bridge.sio.connect.side_effect = [SocketConnectionError("offline"), None]
        self.bridge._stop_event.wait = Mock(return_value=False)

        self.bridge._start_socketio()

        self.assertEqual(self.bridge.sio.connect.call_args_list, [
            call("http://10.0.0.11:80", wait=True, transports=["websocket"]),
            call("http://10.0.0.11:80", wait=True, transports=["websocket"]),
        ])
        self.bridge._stop_event.wait.assert_called_once_with(5.0)
        self.bridge._enqueue_event.assert_called_once_with(
            "connect_error", {"error": "offline"}
        )

    def test_shutdown_interrupts_retry_wait(self):
        waiting = Event()

        def fail_connection(*args, **kwargs):
            waiting.set()
            raise SocketConnectionError("offline")

        self.bridge.sio.connect.side_effect = fail_connection
        self.bridge._sio_thread = Thread(target=self.bridge._start_socketio)
        self.bridge._sio_thread.start()
        self.assertTrue(waiting.wait(1))

        self.bridge.shutdown()

        self.assertFalse(self.bridge._sio_thread.is_alive())
        self.bridge.sio.connect.assert_called_once()

    def test_connection_finishing_during_shutdown_is_disconnected(self):
        def connect_during_shutdown(*args, **kwargs):
            self.bridge.shutdown()

        self.bridge.sio.connect.side_effect = connect_during_shutdown
        self.bridge._start_socketio()
        self.bridge.sio.disconnect.assert_called_once()

    def test_unexpected_error_is_not_retried(self):
        self.bridge.sio.connect.side_effect = ValueError("invalid configuration")
        with self.assertRaisesRegex(ValueError, "invalid configuration"):
            self.bridge._start_socketio()
        self.bridge.sio.connect.assert_called_once()

    def test_warning_dismissal_is_acknowledged_after_ros_thread_processing(self):
        self.bridge._event_queue = queue.Queue()
        self.bridge._enqueue_event = QuizSocketBridge._enqueue_event.__get__(self.bridge)
        self.bridge.state_manager_callback = Mock(return_value=True)
        self.bridge.is_moving = False
        result = []
        worker = Thread(target=lambda: result.append(
            self.bridge._on_undock_warning_dismiss("warning-1")
        ))
        worker.start()
        for _ in range(100):
            if not self.bridge._event_queue.empty():
                break
            time.sleep(0.01)
        self.bridge._on_timer()
        worker.join(timeout=1)
        self.assertFalse(worker.is_alive())
        self.assertEqual(result, [{"dismissed": True}])
        self.bridge.state_manager_callback.assert_called_once_with(
            "undock_warning_dismiss", "warning-1"
        )

    def test_undock_warning_id_is_sent_as_socket_payload(self):
        self.bridge.sio.connected = True
        self.bridge._on_ros_screen_command(
            SimpleNamespace(data="robot-error-undock:warning-1")
        )
        self.bridge.sio.emit.assert_called_once_with("robot-error-undock", "warning-1")


if __name__ == "__main__":
    unittest.main()
