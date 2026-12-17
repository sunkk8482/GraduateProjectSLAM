"""Patrol waypoints and divert to an exit on request using Nav2."""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener


class Mission(Node):
    def __init__(self):
        super().__init__('evacuation_mission')
        self.declare_parameter('patrol_points', [1.6, 0.0, 0.0, 1.6, 1.8, 1.5708,
                                                  0.0, 1.7, 3.14159, 0.0, 0.0, 0.0])
        self.declare_parameter('exit_point', [1.7, 1.0, 0.0])
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('require_amcl_pose', True)
        self.declare_parameter('arrival_delay', 5.0)
        values = self.get_parameter('patrol_points').value
        self.exit_point = self.get_parameter('exit_point').value
        if not values or len(values) % 3 or len(self.exit_point) != 3:
            raise ValueError('patrol_points must contain x, y, yaw triples and exit_point one triple')
        self.points = [values[i:i + 3] for i in range(0, len(values), 3)]
        self.index = 0
        self.mode = 'waiting'
        self.goal_handle = None
        self.pending = False
        self.cancel_requested = False
        self.resume_at = None
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.lifecycle = self.create_client(GetState, 'bt_navigator/get_state')
        self.lifecycle_future = None
        self.navigator_active = False
        self.localized = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lights = self.create_publisher(Int32, 'evacuation/light', 10)
        self.states = self.create_publisher(String, 'evacuation/state', 10)
        self.create_subscription(Bool, 'evacuation/request', self.request_exit, 10)
        self.create_subscription(Bool, 'evacuation/alarm', self.on_alarm, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_localized, 10)
        self.create_timer(0.5, self.tick)
        self.publish_state('waiting_for_alarm', 1)

    def publish_state(self, state, light):
        self.get_logger().info(state)
        self.states.publish(String(data=state))
        self.lights.publish(Int32(data=light))

    def request_exit(self, msg):
        if not msg.data or self.mode != 'patrol':
            return
        self.mode = 'evacuation'
        self.publish_state('evacuation_requested', 2)
        if self.goal_handle is not None:
            self.cancel_requested = True
            self.goal_handle.cancel_goal_async()

    def on_alarm(self, msg):
        if msg.data and self.mode == 'waiting':
            self.mode = 'patrol'
            self.publish_state('alarm_detected', 1)

    def on_localized(self, _msg):
        self.localized = True

    def tick(self):
        if self.mode in ('waiting', 'failed') or self.pending or self.goal_handle is not None:
            return
        if self.resume_at is not None:
            if self.get_clock().now() < self.resume_at:
                return
            self.resume_at = None
            self.mode = 'patrol'
        if not self.action.server_is_ready() or not self.lifecycle.service_is_ready():
            return
        if self.lifecycle_future is None:
            self.lifecycle_future = self.lifecycle.call_async(GetState.Request())
            return
        if not self.lifecycle_future.done():
            return
        try:
            self.navigator_active = self.lifecycle_future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
        except Exception as exc:
            self.get_logger().warning('Cannot read Nav2 state: {}'.format(exc))
            self.navigator_active = False
        self.lifecycle_future = None
        if not self.navigator_active:
            return
        if self.get_parameter('require_amcl_pose').value and not self.localized:
            return
        if not self.tf_buffer.can_transform(self.get_parameter('frame_id').value,
                                            self.get_parameter('robot_frame').value,
                                            rclpy.time.Time()):
            return
        point = self.exit_point if self.mode == 'evacuation' else self.points[self.index]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.get_parameter('frame_id').value
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(point[0]), float(point[1])
        goal.pose.pose.orientation.z = math.sin(float(point[2]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(point[2]) / 2.0)
        self.sent_mode = self.mode
        self.pending = True
        self.publish_state('moving_to_exit' if self.mode == 'evacuation' else 'patrolling',
                           2 if self.mode == 'evacuation' else 1)
        self.action.send_goal_async(goal).add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.pending = False
        try:
            handle = future.result()
        except Exception as exc:
            self.fail('goal request failed: {}'.format(exc))
            return
        if not handle.accepted:
            self.fail('navigation goal rejected')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_result)
        if self.sent_mode == 'patrol' and self.mode == 'evacuation':
            self.cancel_requested = True
            handle.cancel_goal_async()

    def goal_result(self, future):
        self.goal_handle = None
        try:
            status = future.result().status
        except Exception as exc:
            self.fail('navigation result failed: {}'.format(exc))
            return
        if self.cancel_requested:
            self.cancel_requested = False
            if status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
                return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.fail('navigation ended with status {}'.format(status))
            return
        if self.sent_mode == 'evacuation':
            self.publish_state('exit_reached', 3)
            delay = max(0.0, float(self.get_parameter('arrival_delay').value))
            self.resume_at = self.get_clock().now() + Duration(seconds=delay)
        else:
            self.get_logger().info('patrol_waypoint_reached index={}'.format(self.index))
            self.index = (self.index + 1) % len(self.points)

    def fail(self, reason):
        self.mode = 'failed'
        self.get_logger().error(reason)
        self.publish_state('navigation_failed', 1)


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
