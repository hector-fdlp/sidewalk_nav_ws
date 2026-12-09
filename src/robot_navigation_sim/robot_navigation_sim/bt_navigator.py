from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.node import Node


class BtNavigator(Node):
    """Mock Behavior Tree Navigator exposing /navigate_to_pose and publishing /goal_pose at 1 Hz."""

    def __init__(self) -> None:
        super().__init__('bt_navigator')
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)  # 1 Hz

        self.active_goal: PoseStamped | None = None
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            self.execute_callback,
        )

    def timer_callback(self) -> None:
        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'map'

        if self.active_goal is not None:
            goal.pose = self.active_goal.pose
        else:
            goal.pose.position.x = 10.0
            goal.pose.position.y = 2.0
            goal.pose.orientation.w = 1.0

        self.goal_pub.publish(goal)

    def execute_callback(self, goal_handle: ServerGoalHandle) -> NavigateToPose.Result:
        self.get_logger().info('Received /navigate_to_pose action goal')
        self.active_goal = goal_handle.request.pose
        self.timer_callback()  # Forward immediately to /goal_pose
        goal_handle.succeed()
        return NavigateToPose.Result()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BtNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
