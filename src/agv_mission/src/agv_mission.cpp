#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <cmath>
#include <tf/transform_listener.h>
#include <nav_msgs/Odometry.h>
#include <mavros_msgs/CommandLong.h>   
#include <string>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include "ctrl_trans_msgs/ctrl_mode.h"

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

ctrl_trans_msgs::ctrl_mode ctrl_mode_msg;

int count = 0;

int main(int argc, char** argv)
{
    ros::init(argc, argv, "agv_mission");
  
    ros::NodeHandle nh;
    
    ros::Publisher  ctrl_mode_pub = nh.advertise<ctrl_trans_msgs::ctrl_mode>("/ctrl_mode", 10);

    ros::Rate rate(20.0);
 
    MoveBaseClient ac("move_base", true);
 
    while(!ac.waitForServer(ros::Duration(2.0)))
	{
	  	ROS_INFO("Waiting for the move_base action server to come up");
	}
		move_base_msgs::MoveBaseGoal first_goal;
		move_base_msgs::MoveBaseGoal second_goal;
		move_base_msgs::MoveBaseGoal third_goal;
		move_base_msgs::MoveBaseGoal fourth_goal;

		//set up the frame parameters
		first_goal.target_pose.header.frame_id = "map";
		first_goal.target_pose.header.stamp = ros::Time::now();
		second_goal.target_pose.header.frame_id = "map";
		second_goal.target_pose.header.stamp = ros::Time::now();
		third_goal.target_pose.header.frame_id = "map";
		third_goal.target_pose.header.stamp = ros::Time::now();
		fourth_goal.target_pose.header.frame_id = "map";
		fourth_goal.target_pose.header.stamp = ros::Time::now();


		//Define a position and orientation for the robot to reach
		first_goal.target_pose.pose.position.x = 0.0;
		first_goal.target_pose.pose.position.y = -1.58;
		first_goal.target_pose.pose.position.z = 0.0;
		first_goal.target_pose.pose.orientation.w = 1;

		second_goal.target_pose.pose.position.x = 1.1;
		second_goal.target_pose.pose.position.y = -2.27;
		second_goal.target_pose.pose.position.z = 0.0;
		second_goal.target_pose.pose.orientation.w = 1;
		
		// Define a position and orientation for the robot to reach
		third_goal.target_pose.pose.position.x = 0;
		third_goal.target_pose.pose.position.y = -2.71;
		third_goal.target_pose.pose.position.z = 0.0;
		third_goal.target_pose.pose.orientation.w = 1;
		
		//Define a position and orientation for the robot to reach
		fourth_goal.target_pose.pose.position.x = 0;
		fourth_goal.target_pose.pose.position.y = 0;
		fourth_goal.target_pose.pose.position.z = 0;
		fourth_goal.target_pose.pose.orientation.w = 1;
	 
	 	
		// Send the goal 1
		ROS_INFO("Sending first_goal");
		ac.sendGoal(first_goal);
		// Wait an infinite time for the results
		ac.waitForResult();
		// Check if the robot reached its goal
		if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) 
		{
		  ROS_INFO("Report, the base moved to the first goal");
		}
		else 
		{
		  ROS_INFO("The base failed to move to the first goal");
		  return 0;
		}
		// wait for 5 seconds
		ros::param::set("/Robot_pos", "Moving");
		ros::Duration(3.0).sleep();
		
						
		// send the goal 2
		ROS_INFO("Sending second_goal");
		ac.sendGoal(second_goal);
		ac.waitForResult();
		if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) 
		{
		  ROS_INFO("Report, the base moved to the second goal"); 
		}
		else
		{
		  ROS_INFO("The base failed to move to the second goal");
		  return 0;
		}
		ros::param::set("/Robot_pos", "Moving");
		ros::Duration(3.0).sleep();

		
		// send the goal 3
		ROS_INFO("Sending third_goal");
		ac.sendGoal(third_goal);
		ac.waitForResult();
		if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) 
		{
		  ROS_INFO("Report, the base moved to the third goal"); 
		}
		else
		{
		  ROS_INFO("The base failed to move to the third goal");
		  return 0;
		}
		ros::param::set("/Robot_pos", "Moving");
		ros::Duration(3.0).sleep();
		

		
		// send the goal 4
		ROS_INFO("Sending fourth_goal");
		ac.sendGoal(fourth_goal);
		ac.waitForResult();
		
		bool flag_start = false;	

		if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) 
		{
		  ROS_INFO("Report, the base moved to the fourth goal");
		   while(ros::ok())
		  {
		  	 // count++;
			  	  ctrl_mode_msg.ctrl_mode = 1;
			  	  ctrl_mode_pub.publish(ctrl_mode_msg);
		 		  ros::spinOnce();
				  rate.sleep();	
				if(flag_start==false)
				{
					printf("11111111111\r\n");
				  	//system("roslaunch uav_mission uav_mission.launch "); 	
				    system("rosnode kill /apply_calib");
				  	system("rosnode kill /base_footprint_to_base_link");
				  	system("rosnode kill //body_foot_to_base_footprintf");
				  	system("rosnode kill ///move_base1");
				  	system("rosnode kill /tf_imu");
				  	system("rosnode kill /ugv_to_base_link");
				  	system("rosnode kill /imu_filter_madgwick");
				  	system("rosnode kill /imu_launch");
				  	system("rosnode kill /rosserial_starrobot");
				  	system("rosnode kill /starrobot_base_node");
					flag_start = true;
				}

		     /* if(count>=200)
		      {		      	
		        printf("11111111111\r\n");
		      	system("roslaunch complete_mission mission.launch "); 	
		        system("rosnode kill /apply_calib");
		      	system("rosnode kill /base_footprint_to_base_link");
		      	system("rosnode kill /tf_imu");
		      	system("rosnode kill /ugv_to_base_link");
		      	system("rosnode kill /imu_filter_madgwick");
		      	system("rosnode kill /imu_launch");
		      	system("rosnode kill /rosserial_starrobot");
		      	system("rosnode kill /starrobot_base_node");
		      	return 0;		     
		      }*/
		  } 
		}
		else
		{
		  ROS_INFO("The base failed to move to the forth goal");
		  return 0;
		}
		ros::param::set("/Robot_pos", "Moving");
		ros::Duration(5.0).sleep();
				 
		return 0;
}





 
    



