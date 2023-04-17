
#!/usr/bin/env python3

#ROS2 library imports
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

#System imports - not always used but necessary sometimes
import sys
import os

#Import the interfaces here
#using the Herd custom action and TaskAssign custom service
from uf_interfaces.action import Herd
from uf_interfaces.srv import TaskAssign


#Define your class - use package name with camel case capitalization
class HerdClient(Node):
    #Initialize the class
    def __init__(self):
        #Create the node with whatever name (package name + node)
        super().__init__('herding_action_client')

        #Define the action client here
        #self.'varname_action_client' = ActionClient(self, 'ActionType', 'action_topic_name')
        self.action_client = ActionClient(self, Herd, 'herd')
        self.task_service = self.create_service(TaskAssign, 'assign_target', self.target_callback)

        #Define the subscribers here
        #self.'subscriber_var_name' = self.create_subscription('MessageType', '/topic_name', self.'callback_function', 'queue length')

        #Variable to track the current time
        #self.current_time = self.get_clock().now()

    def target_callback(self, request, response):

        target_name = request.target

        self.send_goal(target_name)

        response.success = True
        response.message = "Agent accepted task assignment."
        return response

    #Put function here to send the goal
    def send_goal(self, target_name):
        #Create the goal and pack the desired value into it
        goal_msg = Herd.Goal()
        goal_msg.target = target_name

        #Connect to the action server
        self.action_client.wait_for_server()

        #Send the goal to the server, go to feedback function when we get some feedback
        self._send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

        #When the server is done go to the result callback
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    #Put the response callback here
    def goal_response_callback(self, future):
        #Boiler plate stuff
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        #Get the responses from the server
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    #Put the result callback here
    def get_result_callback(self, future):
        #This just gets the result, prints it, then ends the program
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result.success))
        rclpy.shutdown()

    #Put the feedback callback here
    def feedback_callback(self, feedback_msg):
        #This just gets the feedback and prints it
        feedback = feedback_msg.feedback
        #self.get_logger().info('Received feedback: {0}'.format(feedback.distance))

#This is some boiler plate code that you slap at the bottom
#to make the node work.
#Make sure to update the name of the function and package, etc
#to match your node
def main(args=None):
    rclpy.init(args=args)

    action_client = HerdClient()

    rclpy.spin(action_client)
    action_client.destroy_node()
    rclpy.shutdown()

if __name__ == 'main':
    main()
