"""Lightweight background ROS 2 Jazzy (rclpy) bridge for Kiosk server.

Degrades gracefully if rclpy is unavailable or `gamelanku-ros.service` is stopped,
so Wi-Fi and System tabs in the Kiosk never fail or block.
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from typing import Any


class RosKioskBridge:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pub_lock = threading.Lock()
        self._available = False
        self._init_error = ""
        self._joint_positions: dict[str, float] = {}
        self._joint_ts = 0.0
        self._status: dict[str, Any] = {}
        self._status_ts = 0.0
        self._pending: dict[str, tuple[threading.Event, dict[str, Any]]] = {}

        self._rclpy: Any = None
        self._node: Any = None
        self._pub_joint: Any = None
        self._pub_ctrl: Any = None
        self._JointState: Any = None
        self._String: Any = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        try:
            import rclpy  # type: ignore
            from rclpy.executors import ExternalShutdownException  # type: ignore
            from rclpy.signals import SignalHandlerOptions  # type: ignore
            from sensor_msgs.msg import JointState  # type: ignore
            from std_msgs.msg import String  # type: ignore
        except Exception as exc:
            self._available = False
            self._init_error = f"rclpy belum aktif: {exc}"
            return

        self._rclpy = rclpy
        self._JointState = JointState
        self._String = String

        def _spin() -> None:
            try:
                if not rclpy.ok():
                    # Do NOT hijack SIGTERM/SIGINT from server.py (prevents 90s systemd stop hang)
                    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
                node = rclpy.create_node("gamelanku_kiosk_bridge")
                self._pub_joint = node.create_publisher(JointState, "/gamelanku/joint_cmd", 10)
                self._pub_ctrl = node.create_publisher(String, "/gamelanku/control_cmd", 10)
                node.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
                node.create_subscription(String, "/gamelanku/status", self._on_status, 10)
                node.create_subscription(String, "/gamelanku/control_reply", self._on_reply, 10)
                self._node = node
                self._available = True
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                self._available = False
            except Exception as exc:
                self._available = False
                self._init_error = str(exc)
            finally:
                self._available = False
                with self._pub_lock:
                    self._pub_joint = None
                    self._pub_ctrl = None
                    node = self._node
                    self._node = None
                if node is not None:
                    try:
                        node.destroy_node()
                    except Exception:
                        pass

        self._thread = threading.Thread(target=_spin, name="ros2-kiosk-bridge", daemon=True)
        self._thread.start()

    def shutdown(self) -> None:
        self._available = False
        rclpy = self._rclpy
        if rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _on_joint_states(self, msg: Any) -> None:
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                val = float(p)
                if math.isfinite(val):
                    self._joint_positions[str(n)] = val
            self._joint_ts = time.time()

    def _on_status(self, msg: Any) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            with self._lock:
                self._status = data
                self._status_ts = time.time()

    def _on_reply(self, msg: Any) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        req_id = data.get("req_id")
        if not req_id:
            return
        with self._lock:
            slot = self._pending.get(str(req_id))
            if slot is not None:
                ev, box = slot
                box.update(data)
                ev.set()

    def get_state(self) -> dict[str, Any]:
        now = time.time()
        with self._lock:
            node_alive = self._available and (now - self._status_ts) < 2.5
            status = dict(self._status) if node_alive else {
                "ros_node_alive": False,
                "mode": "sim",
                "torque_enabled": False,
                "estop_active": False,
                "demo_running": False,
                "openrb_connected": False,
                "openrb_port": "",
                "openrb_baudrate": 1000000,
                "online_ids": [],
                "profile_velocity": 30,
                "servos": [],
                "audio": {"active": False, "device": "", "rms_db": -96.0, "peak_pct": 0.0, "clipping": False, "error": ""},
                "playback": {"running": False, "paused": False, "loop": False, "program_id": "", "current_index": -1, "total_steps": 0, "current_name": "", "phase": "idle"},
                "last_error": self._init_error or ("Menunggu node ROS 2 gamelanku-ros.service..." if self._available else "Bridge ROS 2 tidak aktif."),
                "last_info": "",
            }
            status["ros_bridge_ready"] = self._available
            status["ros_node_alive"] = node_alive
            status["joint_positions"] = dict(self._joint_positions)
            return status

    def send_joint_cmd(self, joints: dict[str, float]) -> dict[str, Any]:
        if not self._available:
            return {"ok": False, "error": "Node ROS 2 belum aktif."}
        names: list[str] = []
        positions: list[float] = []
        for k, v in joints.items():
            try:
                f = float(v)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(f):
                continue
            names.append(str(k))
            positions.append(f)
        if not names:
            return {"ok": False, "error": "Target sudut sendi tidak valid."}
        with self._pub_lock:
            if not self._available or self._pub_joint is None:
                return {"ok": False, "error": "Node ROS 2 belum aktif."}
            try:
                msg = self._JointState()
                msg.name = names
                msg.position = positions
                self._pub_joint.publish(msg)
            except Exception as exc:
                return {"ok": False, "error": f"Gagal kirim perintah sendi ROS 2: {exc}"}
        return {"ok": True}

    def send_control_cmd(self, payload: dict[str, Any], wait_reply: bool = True, timeout: float = 4.0) -> dict[str, Any]:
        if not self._available:
            return {"ok": False, "error": "Node ROS 2 (gamelanku-ros.service) belum aktif."}
        req_id = uuid.uuid4().hex[:10]
        body = dict(payload)
        body["req_id"] = req_id

        ev = threading.Event()
        box: dict[str, Any] = {}
        if wait_reply:
            with self._lock:
                self._pending[req_id] = (ev, box)

        try:
            with self._pub_lock:
                if not self._available or self._pub_ctrl is None:
                    return {"ok": False, "error": "Node ROS 2 (gamelanku-ros.service) belum aktif."}
                msg = self._String()
                msg.data = json.dumps(body, ensure_ascii=False)
                self._pub_ctrl.publish(msg)

            if not wait_reply:
                return {"ok": True}

            got = ev.wait(timeout=timeout)
            if not got:
                return {"ok": False, "error": "Timeout menunggu balasan node ROS 2 (pastikan gamelanku-ros.service berjalan)."}
            return box
        except Exception as exc:
            return {"ok": False, "error": f"Gagal kirim perintah ROS 2: {exc}"}
        finally:
            if wait_reply:
                with self._lock:
                    self._pending.pop(req_id, None)
