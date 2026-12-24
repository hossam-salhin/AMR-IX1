#!/usr/bin/env python3
import json
import math
import time
from typing import Any, Dict

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from nav_msgs.msg import OccupancyGrid

ALLOWED_MISSION_SIMPLE = {"start", "pause", "resume", "cancel", "dock"}


class CommandNode(Node):
    """
    Validates incoming dashboard commands from /dashboard/cmd_raw (bridged from
    MQTT amr_ix1/<robot_id>/cmd/#) and maps them to ROS 2 mission, E-stop,
    alert acknowledgment, and Nav2 click-to-goal interfaces.
    """

    def __init__(self):
        super().__init__("amr_command_node")

        self.declare_parameter("cmd_raw_topic", "/dashboard/cmd_raw")
        self.declare_parameter("mission_cmd_topic", "/mission/cmd")
        self.declare_parameter("estop_topic", "/estop")
        self.declare_parameter("estop_reset_topic", "/estop/reset")
        self.declare_parameter("estop_state_topic", "/estop/state")
        self.declare_parameter("alerts_ack_topic", "/alerts/ack")
        self.declare_parameter("goal_pose_topic", "/goal_pose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("cmd_max_age_sec", 15.0)

        self.map_frame = str(self.get_parameter("map_frame").value)
        self.cmd_max_age_sec = max(1.0, float(self.get_parameter("cmd_max_age_sec").value))
        self.estop_latched = False
        self.mission_state = "idle"
        self.map_bounds = None  # (min_x, max_x, min_y, max_y) populated from /map

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.mission_cmd_pub = self.create_publisher(
            String, str(self.get_parameter("mission_cmd_topic").value), 10
        )
        self.estop_pub = self.create_publisher(
            Bool, str(self.get_parameter("estop_topic").value), 10
        )
        self.estop_reset_pub = self.create_publisher(
            Empty, str(self.get_parameter("estop_reset_topic").value), 10
        )
        self.ack_pub = self.create_publisher(
            String, str(self.get_parameter("alerts_ack_topic").value), 10
        )
        self.schedule_cmd_pub = self.create_publisher(
            String, "/mission/schedule_cmd", 10
        )
        self.goal_pose_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter("goal_pose_topic").value), 10
        )

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._active_goal_handle = None

        self.create_subscription(
            Bool,
            str(self.get_parameter("estop_state_topic").value),
            self._estop_state_cb,
            latched_qos,
        )
        self.create_subscription(
            String,
            "/mission/status",
            self._mission_status_cb,
            10,
        )
        self.create_subscription(
            OccupancyGrid,
            "/map",
            self._map_cb,
            latched_qos,
        )
        self.create_subscription(
            String,
            str(self.get_parameter("cmd_raw_topic").value),
            self._raw_cmd_cb,
            10,
        )

        self.get_logger().info("CommandNode ready (validating MQTT Contract v1 cmd/#)")

    def _estop_state_cb(self, msg: Bool):
        self.estop_latched = bool(msg.data)
        if self.estop_latched and self._active_goal_handle is not None:
            try:
                self._active_goal_handle.cancel_goal_async()
            except Exception:
                pass

    def _mission_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.mission_state = str(data.get("state", "idle")).lower().strip()
        except Exception:
            pass

    def _map_cb(self, msg: OccupancyGrid):
        res = float(msg.info.resolution)
        w = int(msg.info.width)
        h = int(msg.info.height)
        if res <= 0.0 or w <= 0 or h <= 0:
            return
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        margin = 0.5
        self.map_bounds = (
            ox - margin,
            ox + w * res + margin,
            oy - margin,
            oy + h * res + margin,
        )

    def _is_robot_busy(self) -> bool:
        return self.mission_state in ("navigating", "inspecting", "docking")

    def _raw_cmd_cb(self, msg: String):
        try:
            envelope = json.loads(msg.data)
            subtopic = str(envelope.get("subtopic", "")).strip()
            payload = envelope.get("payload", {})
            if isinstance(payload, str):
                payload = json.loads(payload)
        except Exception as exc:
            self.get_logger().warning(f"Rejected malformed cmd envelope: {exc}")
            return

        if not isinstance(payload, dict):
            self.get_logger().warning(f"Rejected non-dict cmd payload on {subtopic}")
            return

        # Enforce Contract v1 envelope fields ("v": 1, "ts")
        if payload.get("v") != 1 or not isinstance(payload.get("ts"), (int, float)):
            self.get_logger().warning(
                f"Rejected cmd on '{subtopic}': missing/invalid Contract v1 header ('v':1, 'ts')"
            )
            return

        cmd_age = time.time() - float(payload["ts"])
        if cmd_age > self.cmd_max_age_sec and subtopic != "cmd/estop":
            self.get_logger().warning(
                f"Dropped stale cmd on '{subtopic}': age={cmd_age:.1f}s > max={self.cmd_max_age_sec:.1f}s"
            )
            return

        if subtopic == "cmd/estop":
            self._handle_estop(payload)
        elif subtopic == "cmd/alerts/ack":
            self._handle_alert_ack(payload)
        elif subtopic == "cmd/mission":
            self._handle_mission(payload)
        elif subtopic == "cmd/schedule":
            self._handle_schedule(payload)
        elif subtopic == "cmd/nav/goal":
            self._handle_nav_goal(payload)
        else:
            self.get_logger().warning(f"Ignored unknown command subtopic: '{subtopic}'")

    def _handle_estop(self, payload: Dict[str, Any]):
        action = str(payload.get("action", "trigger")).lower().strip()
        if action in ("trigger", "stop", "engage"):
            out = Bool()
            out.data = True
            self.estop_pub.publish(out)
            # Also cancel active mission/navigation immediately
            cancel_msg = String()
            cancel_msg.data = json.dumps({"command": "pause", "ts": time.time()})
            self.mission_cmd_pub.publish(cancel_msg)
            if self._active_goal_handle is not None:
                try:
                    self._active_goal_handle.cancel_goal_async()
                except Exception:
                    pass
            self.get_logger().error("Dashboard E-STOP TRIGGERED!")
        elif action in ("reset", "release", "clear"):
            self.estop_reset_pub.publish(Empty())
            self.get_logger().warning("Dashboard E-STOP RESET requested.")
        else:
            self.get_logger().warning(f"Invalid cmd/estop action: '{action}'")

    def _handle_alert_ack(self, payload: Dict[str, Any]):
        alert_id = str(payload.get("id", "")).strip()
        if not alert_id:
            self.get_logger().warning("Rejected cmd/alerts/ack without 'id'")
            return
        out = String()
        out.data = json.dumps({"id": alert_id, "ts": time.time()})
        self.ack_pub.publish(out)
        self.get_logger().info(f"Forwarded alert ack for id='{alert_id}'")

    def _handle_mission(self, payload: Dict[str, Any]):
        raw_cmd = str(payload.get("command", "")).strip()
        cmd_lower = raw_cmd.lower()

        if self.estop_latched and cmd_lower not in ("pause", "cancel"):
            self.get_logger().warning(
                f"Blocked mission command '{raw_cmd}' while E-STOP is latched!"
            )
            return

        if self._is_robot_busy() and cmd_lower not in ("pause", "cancel", "resume"):
            self.get_logger().warning(
                f"Blocked mission command '{raw_cmd}' while robot is '{self.mission_state}' (pause or cancel first)!"
            )
            return

        valid = False
        if cmd_lower in ALLOWED_MISSION_SIMPLE:
            valid = True
        elif cmd_lower.startswith("goto:") and len(raw_cmd.split(":", 1)[1].strip()) > 0:
            valid = True

        if not valid:
            self.get_logger().warning(f"Rejected invalid mission command: '{raw_cmd}'")
            return

        out = String()
        out.data = json.dumps({"command": raw_cmd, "ts": time.time()})
        self.mission_cmd_pub.publish(out)
        self.get_logger().info(f"Dispatched mission command: '{raw_cmd}'")

    def _handle_nav_goal(self, payload: Dict[str, Any]):
        if self.estop_latched:
            self.get_logger().warning("Blocked map click-to-goal while E-STOP is latched!")
            return

        if self._is_robot_busy():
            self.get_logger().warning(
                f"Blocked map click-to-goal while robot is '{self.mission_state}' (pause or cancel first)!"
            )
            return

        try:
            x = float(payload["x"])
            y = float(payload["y"])
            yaw = float(payload.get("yaw", 0.0))
        except (KeyError, TypeError, ValueError):
            self.get_logger().warning("Rejected invalid cmd/nav/goal coordinates")
            return

        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            self.get_logger().warning("Rejected non-finite cmd/nav/goal coordinates")
            return

        if self.map_bounds is not None:
            min_x, max_x, min_y, max_y = self.map_bounds
            if not (min_x <= x <= max_x and min_y <= y <= max_y):
                self.get_logger().warning(
                    f"Rejected out-of-bounds map goal ({x:.2f}, {y:.2f}); "
                    f"active /map bounds: x=[{min_x:.1f}, {max_x:.1f}], y=[{min_y:.1f}, {max_y:.1f}]"
                )
                return

        frame = str(payload.get("frame", self.map_frame))
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_pose_pub.publish(pose)

        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warning(
                f"Published /goal_pose ({x:.2f}, {y:.2f}), but NavigateToPose action server is offline"
            )
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose
        send_future = self.nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._on_goal_response)
        self.get_logger().info(
            f"Sent map click-to-goal to Nav2: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}"
        )

    def _on_goal_response(self, future):
        try:
            goal_handle = future.result()
            if goal_handle and goal_handle.accepted:
                self._active_goal_handle = goal_handle
                res_future = goal_handle.get_result_async()
                res_future.add_done_callback(self._on_goal_result)
        except Exception as exc:
            self.get_logger().warning(f"Nav2 goal response error: {exc}")

    def _on_goal_result(self, future):
        try:
            res = future.result()
            status = res.status if res else GoalStatus.STATUS_UNKNOWN
            self.get_logger().info(f"Map click-to-goal finished with status={status}")
        except Exception:
            pass
        finally:
            self._active_goal_handle = None


    def _handle_schedule(self, payload: dict):
        if not isinstance(payload, dict):
            self.get_logger().warning("Rejected non-object cmd/schedule payload")
            return
        rounds = payload.get("rounds")
        if not isinstance(rounds, list):
            self.get_logger().warning("Rejected cmd/schedule without 'rounds' list")
            return
        msg = String()
        msg.data = json.dumps(payload)
        self.schedule_cmd_pub.publish(msg)
        self.get_logger().info(f"Forwarded cmd/schedule ({len(rounds)} round(s)) to /mission/schedule_cmd")

def main(args=None):
    rclpy.init(args=args)
    node = CommandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()