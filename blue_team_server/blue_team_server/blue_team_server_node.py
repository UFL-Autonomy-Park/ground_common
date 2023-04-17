#!/usr/bin/env python3

#This shell code shows how to setup a ROS2 action server that controls the take-off
#of a shitty drone. It waits for a take-off goal - the goal contains the take-off
#height. It sends out feedback with the current height and publishes a desired twist.

#ROS2 library imports
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer

#System imports - not always used but necessary sometimes
import sys
import os

#Other python include
import numpy as np
import math
from dataclasses import dataclass

#Import the interfaces here
#for example, using the geometry_msgs Twist message for
from geometry_msgs.msg import TwistStamped, PoseStamped
from std_msgs.msg import Float64, Bool
from uf_interfaces.msg import Position

#using the Defend custom action
from uf_interfaces.action import Defend

@dataclass
class agent_:
    name: str
    x: float
    y: float
    z: float
    yaw: float

@dataclass
class agent_status_:
    name: str
    status: bool

#Define your class - use package name with camel case capitalization
class BlueTeamServer(Node):

    #Initialize the class
    def __init__(self):
        #Create the node with whatever name (package name + node)
        super().__init__('blue_team_server_node')

        #Define the action server here
        #self.'action_server_variable_name' = ActionServer(self, 'ActionType', 'published_action_name', self.'function_callback')
        self.action_server = ActionServer(self, Defend, 'defend', self.execute_callback)

        #Define the publishers here
        #self.'publisher_var_name' = self.create_publisher('MessageType', '/topic_name', 'queue length')
        self.twist_pub_ = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        #Define the subscribers here
        #self.'subscriber_var_name' = self.create_subscription('MessageType', '/topic_name', self.'callback_function', 'queue length')
        self.position_sub_ = self.create_subscription(PoseStamped, 'pose', self.position_callback, 10)
        self.target_sub_ = self.create_subscription(Position, '/ground/target/pose', self.target_callback, 10)
        self.status_sub_ = self.create_subscription(Bool, '/ground/target/status', self.status_callback, 10)

        #Define parameters here
        self.declare_parameter('kill_radius', 1.0)
        self.declare_parameter('kill_buffer', 0.33)
        self.declare_parameter('max_velocity', 2.0)
        self.declare_parameter('min_velocity', 0.0)

        #Get the parameter values here
        self.kill_radius = self.get_parameter('kill_radius').value
        self.kill_buffer = self.get_parameter('kill_buffer').value
        self.max_velocity = self.get_parameter('max_velocity').value
        self.min_velocity = self.get_parameter('min_velocity').value

        #Define some vars here
        self.targets = []
        self.target_status = [agent_status_('delta', True),agent_status_('sierra', True), agent_status_('bravo', True), agent_status_('hotel', True)]
        self.target_name = None
        self.target_x = None
        self.target_y = None
        self.target_current_status = True

        #Define a rate at which to send commands
        self.rate = 10 #hz

    #This is the execute function that runs when a goal is sent here
    def execute_callback(self, goal_handle):

        #Set the setpoint to whatever the goal is
        self.target_name = goal_handle.request.target
        self.get_logger().warn(self.target_name)

        if not self.pos_data_check():
            #Set the goal repsonse to succeed since the goal was received
            self.get_logger().error('Missing position data on target: {0}'.format(self.target_name))

            #self.get_logger().info('Altitude: {0}'.format(feedback_msg.current_altitude))
        # if not self.status_data_check():
        #     self.get_logger().error('Missing status data on target: {0}'.format(self.target_name))
            #Set the goal repsonse to succeed since the goal was received


        #Set the goal repsonse to succeed since the goal was received
        goal_handle.succeed()

        # for ii in range(len())
        # self.get_logger().error('Missing status data on target: {0}'.format(self.target_name))


        rclpy.spin_once(self,timeout_sec=1/self.rate)

        #self.get_logger().error("Computing distance...")
        self.distance = self.compute_distance_target()
        #self.get_logger().error("Done.\nComputing wpt...")
        self.wpt_goal = self.compute_target_point()
        #self.get_logger().error("Done.")
        self.wpt_x = self.wpt_goal[0]
        self.wpt_y = self.wpt_goal[1]
        self.distance_to_kill = self.wpt_goal[2]

        #self.get_logger().warn('Target x:\t{0}\nTarget y:\t{0}'.format(self.wpt_x,self.wpt_y))

        feedback_msg = Defend.Feedback()
        feedback_msg.distance = self.distance

        #self.get_logger().error('Distance to wpt:\t{0}\n'.format(self.distance_to_kill))
        #self.get_logger().error('Current Status:\t{0}\n'.format(self.target_current_status))


        while (self.distance_to_kill >= self.kill_radius+self.kill_buffer or self.target_current_status):

            # self.get_logger().error('Chasing:\t{0}'.format((self.distance_to_kill >= self.kill_radius+self.kill_buffer and self.target_current_status)))
            self.distance = self.compute_distance_target()
            #self.get_logger().error('Done. Distance:\t{0}\nComputing wpt...'.format(self.distance))
            self.wpt_goal = self.compute_target_point()
            #self.get_logger().error("Done.")
            self.wpt_x = self.wpt_goal[0]
            self.wpt_y = self.wpt_goal[1]
            self.distance_to_kill = self.wpt_goal[2]
            #self.get_logger().error('Distance to wpt:\t{0}\n'.format(self.distance_to_kill))

            #Compute the velocity based on how close we are to the target
            vel = self.compute_twist(self.distance)

            #Pack that into a twist message for the shitty drone
            self.twist_msg = TwistStamped()
            self.twist_msg.header.stamp = self.get_clock().now().to_msg()
            self.twist_msg.twist.linear.x = float(vel[0])
            self.twist_msg.twist.angular.z = float(vel[1])
            self.twist_pub_.publish(self.twist_msg)

            #Update the feedback to show the current altitude
            feedback_msg.distance = self.distance_to_kill
            #Print it so we can see the value
            #self.get_logger().info('Altitude: {0}'.format(feedback_msg.current_altitude))
            #Publish the feedback so the client can do something with it maybe
            goal_handle.publish_feedback(feedback_msg)

            #IMPORTANT! You need to tell ROS that this node needs to loop so that
            #the callbacks run and process the incoming messages with information
            #like the current altitude

            rclpy.spin_once(self,timeout_sec=1/self.rate)

        #Create the result, pack it with the most recent altitude data, then
        #send it to the client node
        result = Defend.Result()
        result.success = "Target neutralized."
        return result

    #Put your callback functions here - these are run whenever the node
    #loops and when there are messages available to process.
    def target_callback(self, msg):
        agent_pos = msg
        if len(self.targets) < 1: #first agent found on topic, add its state
            #self.get_logger().warn("First message")
            #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw)
            agent = agent_(agent_pos.name,agent_pos.x,agent_pos.y,agent_pos.z,agent_pos.yaw)
            self.targets.append(agent)
        elif len(self.targets) >= 1: #more than one agent found on topic
            it = 0
            for ii in range(len(self.targets)): #loop through list to see if its already been seen on topic
                if agent_pos.name == self.targets[ii].name: #if true we've see its state before
                    #self.get_logger().warn("Found repeat name.")
                    #print(agent_pos.name)
                    it = it+1
                    #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct
                    agent = agent_(agent_pos.name,agent_pos.x,agent_pos.y,agent_pos.z,agent_pos.yaw) #make new struct
                    self.targets[ii] = agent #update its state
            if it == 0: #that means we didn't see new agent in the list
                #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct for this new agent
                agent = agent_(agent_pos.name,agent_pos.x,agent_pos.y,agent_pos.z,agent_pos.yaw) #make new struct for this new agent
                self.targets.append(agent) #add it to the list

        if self.target_name != None:
            for ii in range(len(self.targets)): #loop through list to see if its already been seen on topic
                if self.target_name == self.targets[ii].name: #if true we've see its state before
                    self.target_x = self.targets[ii].x
                    self.target_y = self.targets[ii].y
                    break

    def status_callback(self, msg):
        status = msg
        if len(self.target_status) < 1: #first agent found on topic, add its state
            #self.get_logger().warn("First message")
            #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw)
            tmp = agent_status_(status.name,status.bool)
            self.target_status.append(tmp)
        elif len(self.target_status) >= 1: #more than one agent found on topic
            it = 0
            for ii in range(len(self.target_status)): #loop through list to see if its already been seen on topic
                if status.name == self.target_status[ii].name: #if true we've see its state before
                    #self.get_logger().warn("Found repeat name.")
                    #print(agent_pos.name)
                    it = it+1
                    #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct
                    tmp = agent_status_(status.name,status.bool)
                    self.target_status[ii] = (tmp) #update its state
            if it == 0: #that means we didn't see new agent in the list
                #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct for this new agent
                agent = agent_status_(status.name,status.bool) #make new struct for this new agent
                self.target_status.append(agent) #add it to the list

        if self.target_name != None:
            for ii in range(len(self.target_status)): #loop through list to see if its already been seen on topic
                if self.target_name == self.target_status[ii].name: #if true we've see its state before
                    self.target_current_status = self.target_status[ii].status
                    break

    def position_callback(self, msg):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.orientation = msg.pose.orientation

    #Put any other functions you need here
    def compute_target_point(self):
        #Find closest point on circle about target
        x1 = self.x
        y1 = self.y
        x2 = self.target_x
        y2 = self.target_y
        norm = self.compute_distance(x1, y1, x2, y2)
        x = x2 + self.kill_radius*(x2-x1)/norm
        y = y2 + self.kill_radius*(y2-y1)/norm
        m = self.compute_distance(x,y,x1,y1)

        return [x, y, m]

    def compute_distance_target(self):
        x1 = self.x
        y1 = self.y
        x2 = self.target_x
        y2 = self.target_y

        #self.get_logger().error('x1:\t{0}'.format(x1))
        #self.get_logger().error('y1:\t{0}'.format(y1))
        #self.get_logger().error('x2:\t{0}'.format(x2))
        #self.get_logger().error('y2:\t{0}'.format(y2))

        return self.compute_distance(x1, y1, x2, y2)

    def compute_distance(self, x1, y1, x2, y2):
        return np.sqrt((x2-x1)**2+(y2-y1)**2)

    def pos_data_check(self):
        it = 0
        for ii in range(len(self.targets)): #loop through list to see if its already been seen on topic
            if self.target_name == self.targets[ii].name: #if true we've see its state before
                it = it+1
                #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct
                self.target_x = self.targets[ii].x
                self.target_y = self.targets[ii].y
                break
        if it < 1: #that means we didn't see new agent in the list
            return False
        else:
            return True

    def status_data_check(self):
        it = 0
        for ii in range(len(self.target_status)): #loop through list to see if its already been seen on topic
            if self.target_name == self.target_status[ii].name: #if true we've see its state before
                it = it+1
                #agent = agent_(agent_pos.name,agent_pos.x+self.origin_easting,agent_pos.y+self.origin_northing,agent_pos.z,agent_pos.yaw) #make new struct
                self.target_current_status = self.target_status[ii].status
                break
        if it < 1: #that means we didn't see new agent in the list
            return False
        else:
            return True

    def compute_twist(self, dist):
        #If the height is less than the max vel, slowly approach; otherwise
        #fly up there
        if dist > self.kill_radius+self.kill_buffer:
            output1 = self.max_velocity
        else:
            output1 = 0
        output2 = math.atan2(self.wpt_y-self.y, self.wpt_x-self.x)

        return [output1, output2]

#This is some boiler plate code that you slap at the bottom
#to make the node work.
#Make sure to update the name of the function and package, etc
#to match your node
def main(args=None):
    rclpy.init(args=args)

    blue_team_server = BlueTeamServer()
    rclpy.spin(blue_team_server)
    blue_team_server.destroy_node()
    rclpy.shutdown()

if __name__ == 'main':
    main()
