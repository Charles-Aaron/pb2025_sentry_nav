import json
from pathlib import Path
from typing import Any, Dict, Optional, Sequence, Tuple

import rclpy
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Path as PathMsg
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Empty, String


class WebAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__('web_adapter_node')

        self.declare_parameter('action_wait_timeout_sec', 3.0)
        self.declare_parameter('topology_file', '')
        self.declare_parameter('battery_input_topic', '')
        self.declare_parameter('battery_publish_rate', 1.0)
        self.declare_parameter('battery_source_timeout_sec', 3.0)
        self.declare_parameter('battery_fallback_percentage', 0.85)
        self.declare_parameter('battery_fallback_voltage', 24.0)

        self._action_wait_timeout_sec = float(
            self.get_parameter('action_wait_timeout_sec').get_parameter_value().double_value
        )
        self._battery_source_timeout_sec = float(
            self.get_parameter('battery_source_timeout_sec').get_parameter_value().double_value
        )
        self._battery_fallback_percentage = float(
            self.get_parameter('battery_fallback_percentage').get_parameter_value().double_value
        )
        self._battery_fallback_voltage = float(
            self.get_parameter('battery_fallback_voltage').get_parameter_value().double_value
        )

        battery_publish_rate = float(
            self.get_parameter('battery_publish_rate').get_parameter_value().double_value
        )
        battery_publish_rate = max(0.1, battery_publish_rate)

        topology_file_config = self.get_parameter('topology_file').get_parameter_value().string_value
        self._topology_file = self._resolve_topology_file(topology_file_config)
        self._topology_data = self._load_topology_from_disk()

        topology_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._topology_pub = self.create_publisher(String, 'web/topology', topology_qos)
        self.create_subscription(String, 'web/topology/update', self._on_topology_update, 10)

        self._nav_status_pub = self.create_publisher(GoalStatusArray, 'web/nav_status', 10)

        self.create_subscription(PoseStamped, 'web/nav_goal', self._on_nav_goal, 10)
        self.create_subscription(PathMsg, 'web/nav_waypoints', self._on_nav_waypoints, 10)
        self.create_subscription(Empty, 'web/nav_cancel', self._on_nav_cancel, 10)

        self._nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._nav_through_poses_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')

        self.create_subscription(
            GoalStatusArray,
            'navigate_to_pose/_action/status',
            lambda msg: self._forward_nav_status('single', msg),
            10,
        )
        self.create_subscription(
            GoalStatusArray,
            'navigate_through_poses/_action/status',
            lambda msg: self._forward_nav_status('multi', msg),
            10,
        )

        self._active_goal_kind: Optional[str] = None
        self._active_goal_uuid: Optional[Tuple[int, ...]] = None
        self._active_goal_handle: Optional[Any] = None

        self._battery_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self._battery_latest_msg: Optional[BatteryState] = None
        self._battery_latest_time = None

        battery_input_topic = self.get_parameter('battery_input_topic').get_parameter_value().string_value
        self._battery_input_sub = None
        if battery_input_topic and battery_input_topic != 'battery_state':
            self._battery_input_sub = self.create_subscription(
                BatteryState,
                battery_input_topic,
                self._on_battery_input,
                10,
            )
            self.get_logger().info(f'Battery input enabled: {battery_input_topic}')
        elif battery_input_topic:
            self.get_logger().warn('battery_input_topic equals output topic battery_state, fallback mode will be used.')

        self._battery_timer = self.create_timer(1.0 / battery_publish_rate, self._publish_battery_state)
        self._topology_init_timer = self.create_timer(0.5, self._publish_initial_topology)

        self.get_logger().info(
            f'Web adapter ready in namespace "{self.get_namespace()}" with topology file {self._topology_file}'
        )

    def _resolve_topology_file(self, configured: str) -> Path:
        if configured:
            return Path(configured).expanduser()

        namespace = self.get_namespace().strip('/').replace('/', '_')
        if not namespace:
            namespace = 'default'
        return Path.home() / '.ros' / 'pb2025_web_adapter' / f'{namespace}_topology.json'

    def _default_topology(self) -> Dict[str, Any]:
        return {
            'map_name': '',
            'map_property': {},
            'points': [],
            'routes': [],
        }

    def _normalize_topology(self, payload: Any) -> Dict[str, Any]:
        if not isinstance(payload, dict):
            return self._default_topology()

        map_name = payload.get('map_name', '')
        map_property = payload.get('map_property', {})
        points = payload.get('points', [])
        routes = payload.get('routes', [])

        if not isinstance(map_name, str):
            map_name = str(map_name)
        if not isinstance(map_property, dict):
            map_property = {}
        if not isinstance(points, list):
            points = []
        if not isinstance(routes, list):
            routes = []

        return {
            'map_name': map_name,
            'map_property': map_property,
            'points': points,
            'routes': routes,
        }

    def _load_topology_from_disk(self) -> Dict[str, Any]:
        if not self._topology_file.exists():
            return self._default_topology()

        try:
            content = self._topology_file.read_text(encoding='utf-8')
            return self._normalize_topology(json.loads(content))
        except Exception as exc:
            self.get_logger().warn(f'Failed to load topology file, fallback to default: {exc}')
            return self._default_topology()

    def _save_topology_to_disk(self) -> None:
        try:
            self._topology_file.parent.mkdir(parents=True, exist_ok=True)
            self._topology_file.write_text(
                json.dumps(self._topology_data, ensure_ascii=False, indent=2),
                encoding='utf-8',
            )
        except Exception as exc:
            self.get_logger().error(f'Failed to save topology file: {exc}')

    def _publish_topology(self) -> None:
        self._topology_pub.publish(String(data=json.dumps(self._topology_data, ensure_ascii=False)))

    def _publish_initial_topology(self) -> None:
        self._publish_topology()
        if self._topology_init_timer is not None:
            self.destroy_timer(self._topology_init_timer)
            self._topology_init_timer = None

    def _on_topology_update(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            self.get_logger().warn('Received empty topology update, ignored.')
            return

        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f'Invalid topology JSON update ignored: {exc}')
            return

        self._topology_data = self._normalize_topology(parsed)
        self._save_topology_to_disk()
        self._publish_topology()

    def _on_nav_goal(self, msg: PoseStamped) -> None:
        if not self._nav_to_pose_client.wait_for_server(timeout_sec=self._action_wait_timeout_sec):
            self.get_logger().error('navigate_to_pose action server is unavailable.')
            self._publish_synthetic_status(GoalStatus.STATUS_ABORTED)
            return

        goal = NavigateToPose.Goal()
        goal.pose = msg
        future = self._nav_to_pose_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response('single', f))

    def _on_nav_waypoints(self, msg: PathMsg) -> None:
        if not msg.poses:
            self.get_logger().warn('Received empty waypoints, ignored.')
            return

        if len(msg.poses) == 1:
            self._on_nav_goal(msg.poses[0])
            return

        if not self._nav_through_poses_client.wait_for_server(timeout_sec=self._action_wait_timeout_sec):
            self.get_logger().error('navigate_through_poses action server is unavailable.')
            self._publish_synthetic_status(GoalStatus.STATUS_ABORTED)
            return

        goal = NavigateThroughPoses.Goal()
        goal.poses = list(msg.poses)
        future = self._nav_through_poses_client.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response('multi', f))

    def _on_goal_response(self, kind: str, future: Any) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f'Failed to send {kind} navigation goal: {exc}')
            self._publish_synthetic_status(GoalStatus.STATUS_ABORTED)
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn(f'{kind} navigation goal rejected by action server.')
            self._publish_synthetic_status(GoalStatus.STATUS_ABORTED)
            return

        self._active_goal_kind = kind
        self._active_goal_handle = goal_handle
        self._active_goal_uuid = self._to_uuid_tuple(goal_handle.goal_id.uuid)

        self._publish_synthetic_status(GoalStatus.STATUS_ACCEPTED, self._active_goal_uuid)

        result_future = goal_handle.get_result_async()
        goal_uuid = self._active_goal_uuid
        result_future.add_done_callback(lambda f: self._on_goal_result(goal_uuid, f))

    def _on_goal_result(self, goal_uuid: Optional[Tuple[int, ...]], future: Any) -> None:
        try:
            result = future.result()
            status = int(result.status)
        except Exception as exc:
            self.get_logger().error(f'Failed to get navigation result: {exc}')
            status = GoalStatus.STATUS_ABORTED

        self._publish_synthetic_status(status, goal_uuid)

        if goal_uuid is not None and self._active_goal_uuid == goal_uuid:
            self._clear_active_goal()

    def _on_nav_cancel(self, _: Empty) -> None:
        if self._active_goal_handle is None:
            self.get_logger().info('Cancel requested but no active goal.')
            return

        self._publish_synthetic_status(GoalStatus.STATUS_CANCELING, self._active_goal_uuid)

        cancel_future = self._active_goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self._on_cancel_response)

    def _on_cancel_response(self, future: Any) -> None:
        try:
            response = future.result()
            goals_canceling = getattr(response, 'goals_canceling', [])
            if goals_canceling:
                self.get_logger().info('Navigation cancel accepted.')
            else:
                self.get_logger().warn('Navigation cancel request returned empty goals_canceling.')
        except Exception as exc:
            self.get_logger().warn(f'Failed to process cancel response: {exc}')

    def _forward_nav_status(self, kind: str, msg: GoalStatusArray) -> None:
        if self._active_goal_kind is not None and kind != self._active_goal_kind:
            return

        filtered = self._filter_status_list(msg.status_list)
        if not filtered:
            return

        out = GoalStatusArray()
        out.status_list = list(filtered)
        self._nav_status_pub.publish(out)

        latest_status = int(filtered[-1].status)
        if latest_status in (
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_CANCELED,
            GoalStatus.STATUS_ABORTED,
        ) and self._active_goal_uuid is not None:
            matched = any(self._to_uuid_tuple(item.goal_info.goal_id.uuid) == self._active_goal_uuid for item in filtered)
            if matched:
                self._clear_active_goal()

    def _filter_status_list(self, status_list: Sequence[GoalStatus]) -> Sequence[GoalStatus]:
        if self._active_goal_uuid is None:
            return status_list

        return [
            item
            for item in status_list
            if self._to_uuid_tuple(item.goal_info.goal_id.uuid) == self._active_goal_uuid
        ]

    def _publish_synthetic_status(
        self,
        status_code: int,
        goal_uuid: Optional[Tuple[int, ...]] = None,
    ) -> None:
        status = GoalStatus()
        goal_info = GoalInfo()
        goal_info.stamp = self.get_clock().now().to_msg()

        uuid = self._normalize_uuid(goal_uuid or self._active_goal_uuid)
        goal_info.goal_id.uuid = list(uuid)

        status.goal_info = goal_info
        status.status = int(status_code)

        msg = GoalStatusArray()
        msg.status_list = [status]
        self._nav_status_pub.publish(msg)

    def _on_battery_input(self, msg: BatteryState) -> None:
        self._battery_latest_msg = msg
        self._battery_latest_time = self.get_clock().now()
        self._battery_pub.publish(msg)

    def _publish_battery_state(self) -> None:
        now = self.get_clock().now()
        if self._battery_latest_msg is not None and self._battery_latest_time is not None:
            age = now - self._battery_latest_time
            if age <= Duration(seconds=self._battery_source_timeout_sec):
                return

        fallback = BatteryState()
        fallback.header.stamp = now.to_msg()
        fallback.percentage = max(0.0, min(1.0, self._battery_fallback_percentage))
        fallback.voltage = self._battery_fallback_voltage
        fallback.present = True
        fallback.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        fallback.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        fallback.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self._battery_pub.publish(fallback)

    def _clear_active_goal(self) -> None:
        self._active_goal_kind = None
        self._active_goal_uuid = None
        self._active_goal_handle = None

    @staticmethod
    def _to_uuid_tuple(uuid_values: Sequence[int]) -> Tuple[int, ...]:
        return tuple(int(v) for v in uuid_values)

    @staticmethod
    def _normalize_uuid(uuid_values: Optional[Tuple[int, ...]]) -> Tuple[int, ...]:
        if uuid_values is None:
            return tuple([0] * 16)

        values = list(uuid_values[:16])
        if len(values) < 16:
            values.extend([0] * (16 - len(values)))
        return tuple(values)


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)
    node = WebAdapterNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
