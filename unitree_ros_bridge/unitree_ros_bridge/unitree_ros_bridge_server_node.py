#!/usr/bin/env python3

#ROS2 library imports
import rclpy
from rclpy.node import Node

#System imports - not always used but necessary sometimes
import sys
import os

#sys.path.append(os.path.join(os.path.dirname(__file__), '..' , 'include'))
#sys.path.append(os.path.join(os.path.dirname(__file__), '../include'))
sys.path.append('/home/unitree/eloquent_ws/src/unitree_ros_bridge/include/')

#Interface imports
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, Vector3

import socketserver

import flatbufferss
import ROS.Imu.Imu
import ROS.Imu.Header
import ROS.Imu.Stamp
import ROS.Imu.Vec3
import ROS.Imu.Vec4
import ROS.Imu.Vec9

class MyTCPHandler(socketserver.BaseRequestHandler):

    def handle(self):
        buf = 1000
        buf = buf.to_bytes(4, 'little')
        recvd = self.request.recv(1024)

        if not recvd:
            rospy.loginfo("Did not receive data from ROS1 side.")
        else:
            if len(recvd) > 0:
                header = recvd[0:len(buf)]
                id = int.from_bytes(header[0:4], 'little')

                if id==1013:
                    self.unpackImu(recvd[len(buf):])

    def unpackImu(self, data):
        global imu_pub

        imu_msg = Imu()

        rec_msg = ROS.Imu.Imu.Imu.GetRootAsImu(data,0)

        imu_msg = Imu()
        imu_msg.header.stamp.sec = rec_msg.Header().Stamp().Secs()
        imu_msg.header.stamp.nanosec = rec_msg.Header().Stamp().Nsecs()
        imu_msg.header.frame_id = rec_msg.Header().FrameId().decode()

        quat = Quaternion()
        quat.x = rec_msg.Orientation().V1()
        quat.y = rec_msg.Orientation().V2()
        quat.z = rec_msg.Orientation().V3()
        quat.w = rec_msg.Orientation().V4()
        imu_msg.orientation = quat

        imu_msg.orientation_covariance = [rec_msg.OrientationCovariance().V1(), rec_msg.OrientationCovariance().V2(), rec_msg.OrientationCovariance().V3(), rec_msg.OrientationCovariance().V4(), rec_msg.OrientationCovariance().V5(), rec_msg.OrientationCovariance().V6(), rec_msg.OrientationCovariance().V7(), rec_msg.OrientationCovariance().V8(), rec_msg.OrientationCovariance().V9()]

        vec3 = Vector3()
        vec3.x = rec_msg.AngularVelocity().V1()
        vec3.y = rec_msg.AngularVelocity().V2()
        vec3.z = rec_msg.AngularVelocity().V3()
        imu_msg.angular_velocity = vec3

        imu_msg.angular_velocity_covariance = [rec_msg.AngularVelocityCovariance().V1(), rec_msg.AngularVelocityCovariance().V2(), rec_msg.AngularVelocityCovariance().V3(), rec_msg.AngularVelocityCovariance().V4(), rec_msg.AngularVelocityCovariance().V5(), rec_msg.AngularVelocityCovariance().V6(), rec_msg.AngularVelocityCovariance().V7(), rec_msg.AngularVelocityCovariance().V8(), rec_msg.AngularVelocityCovariance().V9()]

        vec3 = Vector3()
        vec3.x = rec_msg.LinearAcceleration().V1()
        vec3.y = rec_msg.LinearAcceleration().V2()
        vec3.z = rec_msg.LinearAcceleration().V3()
        imu_msg.linear_acceleration = vec3

        imu_msg.linear_acceleration_covariance = [rec_msg.LinearAccelerationCovariance().V1(), rec_msg.LinearAccelerationCovariance().V2(), rec_msg.LinearAccelerationCovariance().V3(), rec_msg.LinearAccelerationCovariance().V4(), rec_msg.LinearAccelerationCovariance().V5(), rec_msg.LinearAccelerationCovariance().V6(), rec_msg.LinearAccelerationCovariance().V7(), rec_msg.LinearAccelerationCovariance().V8(), rec_msg.LinearAccelerationCovariance().V9()]

        imu_pub.publish(imu_msg)

#This is some boiler plate code that you slap at the bottom
#to make the node work.
#Make sure to update the name of the function and package, etc
#to match your node
def main(args=None):
    global imu_pub

    rclpy.init(args=args)
    node = Node('unitree_ros_bridge_server_node')

    imu_pub = node.create_publisher(Imu, 'imu/data', 10)

    node.declare_parameter('SERVER_HOST','localhost')
    node.declare_parameter('SERVER_PORT', 8888)

    HOST = node.get_parameter('SERVER_HOST').value
    PORT = node.get_parameter('SERVER_PORT').value

    with socketserver.TCPServer((HOST,PORT), MyTCPHandler) as server:
        server.serve_forever()

    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == 'main':
    main()
