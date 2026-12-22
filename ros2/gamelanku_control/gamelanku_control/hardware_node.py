"""ROS 2 Jazzy node entrypoint for Gamelanku 8-DOF hardware & simulation control."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from .audio_monitor import AlsaLevelMonitor
from .controller_core import RobotControllerCore
from .dxl_driver import DynamixelBusDriver


def _load_description_assets() -> tuple[dict[str, Any] | None, dict[str, float]]:
    demo_clip = None
    ready_pose: dict[str, float] = {}
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("gamelanku_description"))
    except Exception:
        share = Path(__file__).resolve().parents[2] / "gamelanku_description"

    demo_path = share / "config" / "demo_motion.json"
    if demo_path.is_file():
        try:
            demo_clip = json.loads(demo_path.read_text(encoding="utf-8"))
        except Exception:
            pass

    ready_path = share / "config" / "ready_pose.yaml"
    if ready_path.is_file():
        try:
            raw = yaml.safe_load(ready_path.read_text(encoding="utf-8")) or {}
            params = raw.get("/**", {}).get("ros__parameters", {})
            for k, v in params.items():
                if isinstance(k, str) and k.startswith("zeros."):
                    ready_pose[k[len("zeros."):]] = float(v)
        except Exception:
            pass

    return demo_clip, ready_pose


class GamelankuHardwareNode(Node):
    def __init__(self) -> None:
        super().__init__("gamelanku_hardware_node")
        demo_clip, ready_pose = _load_description_assets()
        self._driver = DynamixelBusDriver()
        self._audio = AlsaLevelMonitor()
        self._core = RobotControllerCore(
            driver=self._driver,
            audio_monitor=self._audio,
            demo_clip=demo_clip,
            ready_pose=ready_pose,
        )

        self._pub_joints = self.create_publisher(JointState, "/joint_states", 10)
        self._pub_status = self.create_publisher(String, "/gamelanku/status", 10)
        self._pub_reply = self.create_publisher(String, "/gamelanku/control_reply", 10)

        self.create_subscription(JointState, "/gamelanku/joint_cmd", self._on_joint_cmd, 10)
        self.create_subscription(String, "/gamelanku/control_cmd", self._on_control_cmd, 10)

        self._tick_dt = 0.05  # 20 Hz
        self._status_counter = 0
        self.create_timer(self._tick_dt, self._on_tick)
        self.get_logger().info("gamelanku_hardware_node started (safe startup: mode=sim, torque=OFF)")

    def _on_joint_cmd(self, msg: JointState) -> None:
        try:
            self._core.handle_joint_cmd(list(msg.name), list(msg.position))
        except Exception as exc:
            self.get_logger().error(f"Error handling /gamelanku/joint_cmd: {exc}")

    def _on_control_cmd(self, msg: String) -> None:
        req_id = None
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            req_id = payload.get("req_id")
            result = self._core.handle_control_cmd(payload)
        except Exception as exc:
            self.get_logger().error(f"Error handling /gamelanku/control_cmd: {exc}")
            result = {"ok": False, "error": f"Kesalahan internal node ROS: {exc}"}
        if req_id is not None:
            result = dict(result)
            result["req_id"] = req_id
        out = String()
        out.data = json.dumps(result, ensure_ascii=False)
        self._pub_reply.publish(out)
        # Immediately publish fresh status on every control command
        self._publish_status()

    def _publish_status(self) -> None:
        smsg = String()
        smsg.data = json.dumps(self._core.get_status_dict(), ensure_ascii=False)
        self._pub_status.publish(smsg)

    def _on_tick(self) -> None:
        try:
            self._core.step(self._tick_dt)
            names, positions = self._core.get_joint_state()
            jmsg = JointState()
            jmsg.header.stamp = self.get_clock().now().to_msg()
            jmsg.name = names
            jmsg.position = positions
            self._pub_joints.publish(jmsg)

            self._status_counter += 1
            if self._status_counter % 4 == 0:  # 5 Hz status telemetry
                self._publish_status()
        except Exception as exc:
            self.get_logger().error(f"Error in hardware tick loop: {exc}")

    def shutdown_safe(self) -> None:
        try:
            self._audio.stop()
        except Exception:
            pass
        try:
            self._driver.disconnect()
        except Exception:
            pass


def main() -> None:
    rclpy.init()
    node = GamelankuHardwareNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown_safe()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
