#!/usr/bin/env python

""" calibrate_linear.py - Version 1.1 2013-12-20

    Move the robot 1.0 meter to check on the PID parameters of the base controller.

    Created for the Pi Robot Project: http://www.pirobot.org
    Copyright (c) 2012 Patrick Goebel.  All rights reserved.

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.5
    
    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details at:
    
    http://www.gnu.org/licenses/gpl.html
      
"""

import rospy
from geometry_msgs.msg import Twist
from  std_msgs.msg import String
class CalibrateLinear():
    def __init__(self):
        # Give the node a name
        rospy.init_node('movechatterNode', anonymous=False)
        
        # Set rospy to execute a shutdown function when terminating the script
        rospy.on_shutdown(self.shutdown)
        self.cmd_x = 0
        self.cmd_y = 0
        self.cmd_z = 0
        # How fast will we check the odometry values?
        self.rate = rospy.get_param('~rate', 20)
        r = rospy.Rate(self.rate)
            
        # Publisher to control the robot's speed
        self.cmd_vel = rospy.Publisher('/cmd_vel', Twist, queue_size=5)
		
        rospy.Subscriber("movechatter",String,self.movechatter_callback)
        
        # Give tf some time to fill its buffer
        rospy.sleep(2)
            
        move_cmd = Twist()
        while not rospy.is_shutdown():
            # Stop the robot by default
            move_cmd = Twist() 
            move_cmd.linear.x = self.cmd_x
            move_cmd.linear.y = self.cmd_y
            move_cmd.angular.z = self.cmd_z
            self.cmd_vel.publish(move_cmd)
            r.sleep()
        # Stop the robot
        self.cmd_vel.publish(Twist())
        
    def movechatter_callback(self, data):
		self.cmd_x = float(data.data[0:4])
		self.cmd_y = float(data.data[5:9])
		self.cmd_z = float(data.data[10:14])
		rospy.loginfo(self.cmd_x)
        
    def shutdown(self):
        # Always stop the robot when shutting down the node
        rospy.loginfo("Stopping the robot...")
        self.cmd_vel.publish(Twist())
        rospy.sleep(1)
 
if __name__ == '__main__':
    try:
        CalibrateLinear()
        rospy.spin()
    except:
        rospy.loginfo("Calibration terminated.")

