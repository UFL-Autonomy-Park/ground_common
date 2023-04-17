The purpose of the clearpath ros bridge packages is to only send the minimum topics
between ROS1/ROS2 in order to have a functioning vehicle in both ROS1 and ROS2. There
are ROS1 dependent packages that must be run to make the vehicle function, this package
makes the vehicle dependent data available in ROS2. This package also makes the topics
necessary to control the vehicle accessible in ROS2.

In essence, this package duplicates the low level functionality of the clearpath pkgs
from ROS1 to ROS2.

What this package does not do:
- Does not send sensor data from ROS1-ROS2 (like lidar, camera, etc), if you need
  that kind of sensor data in ROS1 or ROS2, run the respective node in the desired
  ROS version.
- Does not make services, actions, or parameters available across the ROS versions.
  That functionality should just be duplicated in the respective ROS version.
- Does not send the defacto ROS1 package data (robot state estimation, etc) to ROS2,
  ROS2 has the same package (its better) and this bridge package makes the data needed
  to configure robot state estimation available in ROS2.  

The clearpath ros bridge series of packages consists of four nodes. There are two
ROS2 nodes and two ROS1 nodes. Each side has a tcp server node and a tcp client node.

The client nodes subscribe to the topics to be sent over to the other side via tcp, while
the server nodes listen to the tcp port and publishes the data to the correct topic.

The ROS1/ROS2 topic messages are serialized using flatbuffers, which just packs the
data into a big struct and turns it into an array of bytes. A message ID is put at
the front of the serialized data so the receiving node knows which flatbuffer type
it is and can deserialize it accordingly. The following are the message ID's for
the respective ROS message.  

1010: JointState
1011: CmdVel
1012: E Stop
1013: Imu
1014: Vehicle Info
1015: GPS
