
#ROS imports
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer

#System imports - not always used but necessary sometimes
import sys
import os

#Numpy - includes some math functions
import numpy as np
import math

#Import the interfaces here
#for example, using the geometry_msgs Twist message for
from geometry_msgs.msg import TwistStamped, PoseStamped
from uf_interfaces.msg import Position

#using the Herd custom action
from uf_interfaces.action import Herd

#Define your class - use package name with camel case capitalization
class HerdingActionServer(Node):

    #Initialize the class
    def __init__(self):
        #Create the node with whatever name (package name + node)
        super().__init__('herding_action_server')

        #Define the action server here
        #self.'action_server_variable_name' = ActionServer(self, 'ActionType', 'published_action_name', self.'function_callback')
        self.action_server = ActionServer(self, Herd, 'herd', self.execute_callback)

        #Define the publishers here
        #self.'publisher_var_name' = self.create_publisher('MessageType', '/topic_name', 'queue length')
        self.twist_pub_ = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        #Define the subscribers here
        #self.'subscriber_var_name' = self.create_subscription('MessageType', '/topic_name', self.'callback_function', 'queue length')
        self.target_sub_ = self.create_subscription(Position, '/ground/target/pose', self.target_callback, 1000)
        self.position_sub_ = self.create_subscription(PoseStamped, 'pose', self.position_callback, 10)

        #define parameters
        self.declare_parameter('x_goal', 0.0)
        self.declare_parameter('y_goal', 0.0)
        self.declare_parameter('goal_radius', 3.0)

        self.declare_parameter('max_velocity', 1.0)
        self.declare_parameter('min_velocity', 0.0)

        self.declare_parameter('origin_rotation', 0.9686263)
        self.declare_parameter('origin_x', 368305.0700699703)
        self.declare_parameter('origin_y', 3278357.100811797)

        self.declare_parameter('backstep_control_gain', 1.0001) # DO NOT TOUCH THIS
        self.declare_parameter('control_gain', 18.0) # > 17 for reference

        self.x_goal = self.get_parameter('x_goal').value
        self.y_goal = self.get_parameter('y_goal').value
        self.goal_radius = self.get_parameter('goal_radius').value

        self.origin_rotation = self.get_parameter('origin_rotation').value
        self.origin_x = self.get_parameter('origin_x').value
        self.origin_y = self.get_parameter('origin_y').value

        self.max_velocity = self.get_parameter('max_velocity').value
        self.min_velocity = self.get_parameter('min_velocity').value

        self.k1 = self.get_parameter('backstep_control_gain').value
        self.k2 = self.get_parameter('control_gain').value

        #Define the current distance
        self.distance_remaining = 999.0
        self.targetname = None
        self.target = None

        #Define spin rate
        self.rate = 10.0

    #This is the execute function that runs when a goal is sent here
    def execute_callback(self, goal_handle):

        #Set the setpoint to whatever the goal is plus radius of 'cage'
        self.targetname = goal_handle.request.target
        feedback_msg = Herd.Feedback()
        waiting_on_data = True
        while waiting_on_data:
            self.get_logger().warn("waiting on data...")
            feedback_msg.distance = self.distance_remaining
            if not self.targetname == None:
                if not self.target == None:
                    waiting_on_data = False
            rclpy.spin_once(self,timeout_sec=1/self.rate)

        self.get_logger().warn(str(self.distance_remaining))
        self.get_logger().warn(str(self.goal_radius))

        while  self.distance_remaining >= self.goal_radius:
            #Compute the error signal
            error = self.distance(self.target[0], self.target[1], self.x_goal, self.y_goal)
            #!/usr/bin/env python3
            #self.get_logger().warn(str(self.target[1]))
            u = self.u(self.target, [self.x_goal, self.y_goal], [self.x, self.y])

            #heading = self.compute_heading(u)
            #u = math.sqrt(u[0]**2 + u[1]**2)
            #velocity = self.compute_velocity(u)

            #Pack that into a twist message for the dog
            self.twist_msg = TwistStamped()
            self.twist_msg.header.stamp = self.get_clock().now().to_msg()
            self.twist_msg.twist.linear.x = u[0]
            self.twist_msg.twist.linear.y = u[1]
            self.twist_pub_.publish(self.twist_msg)

            #Update the feedback to show the current distance
            self.distance_remaining = self.distance(self.target[0], self.target[1], self.x_goal, self.y_goal)
            feedback_msg.distance = float(self.distance_remaining)

            #Print it so we can see the value
            #self.get_logger().info('Distance: {0}'.format(feedback_msg.current_distance))
            #Publish the feedback so the client can do something with it maybe
            goal_handle.publish_feedback(feedback_msg)

            #IMPORTANT! You need to tell ROS that this node needs to loop so that
            #the callbacks run and process the incoming messages with information
            #like the current altitude
            rclpy.spin_once(self,timeout_sec=1/self.rate)

            #Set the goal repsonse to succeed since the altitude was reached
        goal_handle.succeed()

        #Create the result, pack it with the most recent altitude data, then
        #send it to the client node
        result = Herd.Result()
        result.success = "success"
        return result

    #Put your callback functions here - these are run whenever the node
    #loops and when there are messages available to process.
    def target_callback(self, msg):
        if not self.targetname == None:
            if msg.name == self.targetname:
                #self.get_logger().warn("Target Callback")
                self.target = [msg.x, msg.y]

    def position_callback(self, msg):
        # q = self.origin_rotation
        # dx = msg.pose.position.x - self.origin_x
        # dy = msg.pose.position.y - self.origin_y
        # self.x = math.cos(q)*dx + math.sin(q)*dy
        # self.y = math.cos(q)*dy - math.sin(q)*dx
        # self.get_logger().error('Position: \t{0} \t{1}'.format(self.x, self.y))
        #
        # self.orientation = msg.pose.orientation

        self.x = msg.pose.position.x
        self.y = msg.pose.position.y


    def distance(self, x1, y1, x2, y2):
        temp = math.sqrt((x2-x1)**2 + (y2-y1)**2)
        return temp

    #target dynamics
    # def g(self, x, y, hx, hy):
    #     e_t = [x[0] - y[0], x[1] - y[1]]
    #
    #     if np.linalg.norm(e_t) < 5:
    #         return 15*e_t
    #     else:
    #         h1 = hx*np.sin(x[1])
    #         h2 = hy*np.cos(x[0])
    #         return np.array([h1, h2])

    #Leader Agent Controller
    def u(self, x, xg, y):

        #Position Error
        e = [x[0] - xg[0], x[1] - xg[1]]
        e1 = [y[0] - x[0], y[1] - x[1]]
        self.get_logger().error('Err: \t{0} \t{1}'.format(e[0], e[1]))

        #Backstepping Control Law
        yd = [self.k1*e[0] + xg[0], self.k1*e[1] + xg[1]]

        #Backstepping Error
        eta = [yd[0] - y[0], yd[1] - y[1]]

        #Control Law
        u =  [self.k2*eta[0] + e[0], self.k2*eta[1] + e[1]]
        u2 = [self.k2*e[0], self.k2*e[1]]
        u1 = [-0.1*e1[0], -0.1*e1[1]]
        return u

    def compute_heading(self, u):
        return math.atan2(u[1],u[0])

    def compute_velocity(self, u):
            #If the height is less than the max vel, slowly approach; otherwise
            #fly up there
            output = max(min(u, self.max_velocity), self.min_velocity)/self.rate
            return output

#This is some boiler plate code that you slap at the bottom
#to make the node work.
#Make sure to update the name of the function and package, etc
#to match your node
def main(args=None):
    rclpy.init(args=args)

    action_server_herding = HerdingActionServer()
    rclpy.spin(action_server_herding)
    action_server_herding.destroy_node()
    rclpy.shutdown()

if __name__ == 'main':
    main()
