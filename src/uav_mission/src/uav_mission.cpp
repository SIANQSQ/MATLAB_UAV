#include <lib_library.h>
#include <uav_mission.h>
#include "ctrl_trans_msgs/ctrl_mode.h"

bool flag_offboard = false;

ctrl_trans_msgs::ctrl_mode ctrl_mode_msg;
//ctrl_mode_msg.ctrl_mode = 0; 
void ctrl_mode_cb(const ctrl_trans_msgs::ctrl_mode::ConstPtr& msg)
{
	ctrl_mode_msg = *msg;
}
int mission_num = 0; 

int main(int argc, char** argv)
{
	//防止中文输出乱码
	setlocale(LC_ALL, "");

	ros::init(argc, argv, "uav_mission");
    //创建节点句柄
  	ros::NodeHandle nh; 
	//创建一个Subscriber订阅者，订阅名为/mavros/state的topic，注册回调函数state_cb
	ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);   
	//创建一个Subscriber订阅者，订阅名为/mavros/local_position/odom的topic，注册回调函数local_pos_cb
	ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);
	//订阅实时位置信息
    ros::Subscriber object_pos_sub = nh.subscribe<geometry_msgs::PointStamped>("object_position", 100, object_pos_cb); 
    
    //订阅二维码实时位置信息
    ros::Subscriber ar_pos_sub = nh.subscribe("/ar_pose_marker", 100, ar_marker_cb);
    //创建一个Subscriber订阅者，订阅名为/ctrl_mode，ctrl_trans_msgs:::ctrl_mode，队列长度10
    ros::Subscriber ctrl_mode_sub = nh.subscribe<ctrl_trans_msgs::ctrl_mode>("/ctrl_mode", 10, ctrl_mode_cb);
     
	//发布无人机多维控制话题
	ros::Publisher  mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);  
	 
	//创建一个服务客户端，连接名为/mavros/cmd/arming的服务，用于请求无人机解锁
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    //创建一个服务客户端，连接名为/mavros/set_mode的服务，用于请求无人机进入offboard模式
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");   
    //请求控制舵机客户端
    ros::ServiceClient ctrl_pwm_client = nh.serviceClient<mavros_msgs::CommandLong>("mavros/cmd/command");
    //设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
    ros::Rate rate(20);
   
    //等待连接到飞控
    while(ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }
    //设置无人机的期望位置
	setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
	setpoint_raw.coordinate_frame = 1;


	//与小车任务结束点坐标保持一致！！！
	setpoint_raw.position.x = 0 ;
	setpoint_raw.position.y = 0 ;
	setpoint_raw.position.z = ALTITUDE ;
	setpoint_raw.yaw        = 0;

    //send a few setpoints before starting
    for(int i = 100; ros::ok() && i > 0; --i)
    {
		mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }

    //定义客户端变量，设置为offboard模式
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
    
    //定义客户端变量，请求无人机解锁
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    //记录当前时间，并赋值给变量last_request
    ros::Time last_request = ros::Time::now();

    
    //此处控制两路舵机，通道5和6，int型0-100代表占空比
    lib_pwm_control(20,20);
	ctrl_pwm_client.call(lib_ctrl_pwm);


    ctrl_mode_msg.ctrl_mode = 0; 
    while(ros::ok())
    {
		if(ctrl_mode_msg.ctrl_mode == 1) 
		{
			break;
		}
		printf("ctrl_mode = %d",ctrl_mode_msg.ctrl_mode);
		ROS_INFO("等待命令中");
		ros::spinOnce();
        rate.sleep();
	}
    
 	//此处满足一次请求进入offboard模式即可，官方例成循环切入offboard会导致无人机无法使用遥控器控制
    while(ros::ok())
    {
        if( current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)))
        {  	
       		if( set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
            {
		        ROS_INFO("Offboard enabled");
		    }
		    last_request = ros::Time::now();  
       	}
        else 
		{
			if(!current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0)))
			{
		    	if( arming_client.call(arm_cmd) && arm_cmd.response.success)
				{
				    ROS_INFO("Vehicle armed");
				}
		        last_request = ros::Time::now();
			}
		}
		//当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
		if(fabs(local_pos.pose.pose.position.z - ALTITUDE)<0.2)
		{
			if(ros::Time::now() - last_request > ros::Duration(3.0))
			{
				mission_num = 1;
				break;
			}
		}
		//2、添加时间判断，使得无人机跳出模式切换循环
		if(ros::Time::now() - last_request > ros::Duration(16.0))
		{
			mission_num = 1;
			break;
		}		
		mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    } 

	//定义任务计时标志位
	bool tmp_time_record_start_flag = false;
	//定义任务计时变量
	ros::Time tmp_mission_success_time_record;


	float tmp_x = 0;
	float tmp_y = 0;	

	int tmp_mission = 1;
	while (ros::ok())
	{
		/*if (tmp_mission != mission_num)
		{
			tmp_mission = mission_num;
			printf("mission_num = %d\r\n", mission_num);
		}*/
		printf("mission_num = %d\r\n", mission_num);
		switch (mission_num)
		{
		case 1:

			//起飞点与小车结束坐标点保持一致！！！
			if (mission_pos_cruise(0, 0, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 2;
				}
			}
			break;
		//识别框
		case 2:
			//识别函数，识别到的类型，
			if (object_recognize_track("square", 0, 1, ALTITUDE, 20, 0.10))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 3;
				}
			}
			break;
		//穿框
		case 3:
			if (target_through(3.2, 0.0, ALTITUDE, 0))
			{
					mission_num = 4;
			}
			break;
		//第一个二维码
		case 4:
			if(mission_pos_cruise(4.0, 0, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 5;
				}
			}
			break;

		case 5:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (tmp_time_record_start_flag == false)
				{
					tmp_time_record_start_flag = true;

					lib_pwm_control(100, 100);
					ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0))
				{
					
					lib_pwm_control(0, 0);
					ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 6;
				}
			}

			//20秒超时
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 6;
				}
			}

			break;
		//第二个二维码
		case 6:
			if(mission_pos_cruise(4.0, -1.2, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 7;
				}
			}
			break;

		case 7:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (tmp_time_record_start_flag == false)
				{
					tmp_time_record_start_flag = true;

					lib_pwm_control(100, 100);
					ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0))
				{
					lib_pwm_control(0, 0);
					ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 8;
				}
			}

			//20秒超时
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 8;
				}
			}

			break;
		//第三个二维码
		case 8:
			if(mission_pos_cruise(4.0, -2.6, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 9;
				}
			}
			break;

		case 9:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (tmp_time_record_start_flag == false)
				{
					tmp_time_record_start_flag = true;

					//lib_pwm_control(100, 100);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0))
				{
					//lib_pwm_control(0, 0);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 10;
				}
			}

			//20秒超时
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 10;
				}
			}

			break;
		//调整识别位置
		case 10:
			if(mission_pos_cruise(4.0, -2.6, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 11;
				}
			}
			break;
		//摄像头朝向框
		case 11:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 3.14, 0.2))
			{
				if (lib_time_record_func(3.0, ros::Time::now()))
				{
					mission_num = 12;
				}
			}
			break;
		//识别框
		case 12:
			if (object_recognize_track("square", 3.14, -1, ALTITUDE, 20, 0.15))
			{
				mission_num = 13;
			}
			break;
		//穿框
		case 13:
			if (target_through(-3.5, 0, ALTITUDE, 3.14)) 
			{
				mission_num = 14;
			}
			break;
		//回终点位置
		case 14:
			if(mission_pos_cruise(0, 0, ALTITUDE, 3.14, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 15;
				}
			}
			break;
		//识别终点二维码
		case 15:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (lib_time_record_func(0.1, ros::Time::now()))
				{
					tmp_x = local_pos.pose.pose.position.x;
					tmp_y = local_pos.pose.pose.position.y;
					mission_num = 16;
				}
			}
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
					mission_num = 16;
			}
			break;
		//降落
		case 16:
			if (mission_pos_cruise(tmp_x, tmp_y, -0.2, 3.14, 0.15))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 17;
				}
			}
			break;
		//降落
		case 161:
			tmp_x = local_pos.pose.pose.position.x;
			tmp_y = local_pos.pose.pose.position.y;
			if (mission_pos_cruise(tmp_x, tmp_y, -0.15, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 17;
				}
			}
			break;
		/*
		case 4:
			if (mission_pos_cruise(3.7, 0.0, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 41;
				}
			}
			break;
		case 41:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 0, 0.2))
			{
					mission_num = 42;
			}
			break;
		case 42:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (tmp_time_record_start_flag == false)
				{
					tmp_time_record_start_flag = true;

					//lib_pwm_control(100, 100);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0))
				{
					//lib_pwm_control(0, 0);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 5;
				}
			}

			//20秒超时
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 5;
				}
			}

			break;

		case 5:
			if (mission_pos_cruise(3.7, -1.2, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 51;
				}
			}
			break;
		case 51:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 0, 0.2))
			{
				mission_num = 52;
			}
			break;
		case 52:
			if (ar_lable_land(0.2, marker.id, ALTITUDE)) {
				if (tmp_time_record_start_flag == false) {
					tmp_time_record_start_flag = true;

					//lib_pwm_control(100, 100);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0)) {
					//lib_pwm_control(0, 0);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 6;
				}
			}

			//20秒超时
			else
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 6;
				}
			break;

		case 6:
			if (mission_pos_cruise(3.7, -2.4, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 61;
				}
			}
			break;
		case 61:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 0, 0.2))
			{
				mission_num = 62;
			}
			break;
		case 62:
			if (ar_lable_land(0.2, marker.id, ALTITUDE)) {
				if (tmp_time_record_start_flag == false) {
					tmp_time_record_start_flag = true;

					//lib_pwm_control(100, 100);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("开启激光笔");
					tmp_mission_success_time_record = ros::Time::now();
				}

				//成功后日志应该有开关激光笔的打印
				if (ros::Time::now() - tmp_mission_success_time_record > ros::Duration(1.0)) {
					//lib_pwm_control(0, 0);
					//ctrl_pwm_client.call(lib_ctrl_pwm);

					ROS_INFO("关闭激光笔");
					tmp_time_record_start_flag = false;
					mission_num = 7;
				}
			}

			//20秒超时
			else
				if (lib_time_record_func(20.0, ros::Time::now()))
				{
					mission_num = 7;
				}
			break;

		case 7:
			if (mission_pos_cruise(4.0, -2.4, ALTITUDE, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 71;
				}
			}
			break;
		case 71:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 3.14, 0.2))
			{
				mission_num = 777;
			}
			break;
		case 777:
			if(lib_time_record_func(3.0, ros::Time::now()))
			{
				mission_num = 72;
			}
		case 72:
			if (object_recognize_track("ring", 3.14, -1, ALTITUDE, 20, 0.10))
			{
				mission_num = 73;
			}
			break;
		case 73:
			if (target_through(-3.3, 0, ALTITUDE, 3.14)) 
			{
				mission_num = 8;
			}
			break;

		case 8:
			if (mission_pos_cruise(0.1, -0.1, ALTITUDE, 0,0.2))
			{
				mission_num = 81;
			}
			break;
		case 81:
			if (current_position_cruise(0.0, 0.0, ALTITUDE, 0, 0.2))
			{
				mission_num = 82;
			}
			break;
		case 82:
			if (ar_lable_land(0.2, marker.id, ALTITUDE))
			{
				if (lib_time_record_func(0.1, ros::Time::now()))
				{
					tmp_x = local_pos.pose.pose.position.x;
					tmp_y = local_pos.pose.pose.position.y;
					mission_num = 9;
				}
			}
			else
			{
				if (lib_time_record_func(20.0, ros::Time::now()))
					mission_num = 9;
			}
			break;

		case 9:
			if (mission_pos_cruise(tmp_x, tmp_y, 0.2, 0, 0.2))
			{
				if (lib_time_record_func(1.0, ros::Time::now()))
				{
					mission_num = 10;
				}
			}
			break;
		*/

		case 17:
			ROS_INFO("AUTO.LAND");
			offb_set_mode.request.custom_mode = "AUTO.LAND";
			set_mode_client.call(offb_set_mode);
			mission_num = 17;
			break;
		}
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();
	}
	return 0;
}








