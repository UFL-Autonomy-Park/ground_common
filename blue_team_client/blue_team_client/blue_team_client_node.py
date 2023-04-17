import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from uf_interfaces.action import Defend
from uf_interfaces.srv import TaskAssign

class BlueTeamClient(Node):

    def __init__(self):
        super().__init__('blue_team_client')
        self.action_client = ActionClient(self, Defend, 'defend')
        self.task_service = self.create_service(TaskAssign, 'assign_target', self.target_callback)

    def target_callback(self, request, response):

        target_name = request.target

        self.send_goal(target_name)

        response.success = True
        response.message = "Agent accepted task assignment."
        return response

    def send_goal(self, target):
        goal_msg = Defend.Goal()
        goal_msg.target = target

        self.action_client.wait_for_server()

        self.send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result.success))

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info('Received feedback: {0}'.format(feedback.distance))


def main(args=None):
    rclpy.init(args=args)

    action_client = BlueTeamClient()

    rclpy.spin(action_client)


if __name__ == '__main__':
    main()
