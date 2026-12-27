/**************************************************
FUNCTION:订阅主机位置和姿态信息，通过PID控制进行编队
***************************************************/
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Float32MultiArray.h>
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

#define ALTITUDE  0.6

using namespace std;

mavros_msgs::PositionTarget setpoint_raw;

mavros_msgs::State current_state;
void state_cb(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

//定义变量，用于接收无人机的里程计信息
tf::Quaternion quat;
double roll, pitch, yaw;
float init_position_x_take_off = 0;
float init_position_y_take_off = 0;
float init_position_z_take_off = 0;
float init_yaw_take_off = 0;
bool flag_init_position = false;
nav_msgs::Odometry local_pos;
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg) {
    local_pos = *msg;
    tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    if (flag_init_position == false && (local_pos.pose.pose.position.z != 0) && yaw != 0) {
        init_position_x_take_off = local_pos.pose.pose.position.x;
        init_position_y_take_off = local_pos.pose.pose.position.y;
        init_position_z_take_off = local_pos.pose.pose.position.z;
        init_yaw_take_off = yaw;
        flag_init_position = true;
    }
}

float master_position_x = 0;
float master_position_y = 0;
float master_position_z = 0;
float master_vx = 0;
float master_vy = 0;
float master_vz = 0;
float master_roll = 0;
float master_pitch = 0;
float master_yaw = 0;
std_msgs::Float32MultiArray master_pos_msg;
//bool master_has_taken_off = false; // 新增标志位

ros::ServiceClient set_mode_client; // 声明 set_mode_client 为全局变量

/*
void triggerLandingMode() {
    // 实现从机降落模式的触发逻辑
    ROS_INFO("Triggering landing mode for the slave.");
    // 这里添加具体的降落模式触发代码
    mavros_msgs::SetMode atl_set_mode;
    atl_set_mode.request.custom_mode = "AUTO.LAND";
    
    if (set_mode_client.call(atl_set_mode) && atl_set_mode.response.mode_sent) {
        ROS_INFO("Landing mode triggered.");
        ros::shutdown();
    }
}
*/

void master_pos_cb(const std_msgs::Float32MultiArray::ConstPtr& msg) {
    //接受的主机x,y位置及方向角；
    master_pos_msg = *msg;
    master_position_x = master_pos_msg.data[0];
    master_position_y = master_pos_msg.data[1];
    master_position_z = master_pos_msg.data[2];
    master_vx = master_pos_msg.data[3];
    master_vy = master_pos_msg.data[4];
    master_vz = master_pos_msg.data[5];
    master_roll = master_pos_msg.data[6];
    master_pitch = master_pos_msg.data[7];
    master_yaw = master_pos_msg.data[8];
    ROS_INFO("position =   %0.3f,%0.3f,%0.3f", master_position_x, master_position_y, master_position_z);
    ROS_INFO("velocity =   %0.3f,%0.3f,%0.3f", master_vx, master_vy, master_vz);
    ROS_INFO("quat     =   %0.3f,%0.3f,%0.3f", master_roll, master_pitch, master_yaw);

    /*
    // 判断主机是否已经起飞
    float takeoff_threshold_z = 0.3; // 设定起飞高度阈值
    if (!master_has_taken_off && master_position_z > takeoff_threshold_z) {
        master_has_taken_off = true;
    }

    // 判断主机的位置状态并触发从机降落模式
    float landing_threshold_z = 0.1; // 设定降落高度阈值
    if (master_has_taken_off && master_position_z < landing_threshold_z) {
        triggerLandingMode();
    }
    */
}

//X,Y位置控制PID参数
float p_ctrl_position_x = 0.5;
float d_ctrl_position_x = 0.2;
float p_ctrl_position_y = 0.5;
float d_ctrl_position_y = 0.2;
void pid_control() {
    static float last_error_position_x = 0;
    static float last_error_position_y = 0;

    //自身位置和主机位置偏差作为差值
    float error_position_x = -1 * (local_pos.pose.pose.position.x - master_position_x - init_position_x_take_off);
    float error_position_y = -1 * (local_pos.pose.pose.position.y - master_position_y - init_position_y_take_off);

    //0.08米之内的误差不做调节，否则控制太频繁
    if ((fabs(local_pos.pose.pose.position.x - master_position_x - init_position_x_take_off) <= 0.08)) error_position_x = 0;
    if ((fabs(local_pos.pose.pose.position.y - master_position_y - init_position_y_take_off) <= 0.08)) error_position_y = 0;

    //通过速度进行PID闭环控制，调小误差
    setpoint_raw.velocity.x = error_position_x * p_ctrl_position_x + (error_position_x - last_error_position_x) * d_ctrl_position_x;
    setpoint_raw.velocity.y = error_position_y * p_ctrl_position_y + (error_position_y - last_error_position_y) * d_ctrl_position_y;

    //限制最大速度，提高安全性
    if (setpoint_raw.velocity.x < -0.5) setpoint_raw.velocity.x = -0.5;
    if (setpoint_raw.velocity.x > 0.5) setpoint_raw.velocity.x = 0.5;

    if (setpoint_raw.velocity.y < -0.5) setpoint_raw.velocity.y = -0.5;
    if (setpoint_raw.velocity.y > 0.5) setpoint_raw.velocity.y = 0.5;

    if (setpoint_raw.velocity.x > -0.08 && setpoint_raw.velocity.x < 0) setpoint_raw.velocity.x = -0.08;
    if (setpoint_raw.velocity.x < 0.08 && setpoint_raw.velocity.x > 0) setpoint_raw.velocity.x = 0.08;

    if (setpoint_raw.velocity.y > -0.08 && setpoint_raw.velocity.y < 0) setpoint_raw.velocity.y = -0.08;
    if (setpoint_raw.velocity.y < 0.08 && setpoint_raw.velocity.y > 0) setpoint_raw.velocity.y = 0.08;

    //刷新差值
    last_error_position_x = error_position_x;
    last_error_position_y = error_position_y;

    ROS_INFO("velocity:%0.2f , %0.2f", setpoint_raw.velocity.x, setpoint_raw.velocity.y);
}

int main(int argc, char *argv[]) {
    ros::init(argc, argv, "slave_follow1");

    ros::NodeHandle nh;

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 100, state_cb);

    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 100, local_pos_cb);

    ros::Subscriber target_pos_sub = nh.subscribe<std_msgs::Float32MultiArray>("/received_data", 100, master_pos_cb);

    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");

    ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

    ros::Rate rate(20.0);

    while (ros::ok() && current_state.connected) {
        ros::spinOnce();
        rate.sleep();
    }

    setpoint_raw.type_mask = 1 + 2 /*+ 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 */+ 2048;
    setpoint_raw.coordinate_frame = 1;
    setpoint_raw.position.x = init_position_x_take_off + 0;
    setpoint_raw.position.y = init_position_y_take_off + 0;
    setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
    mavros_setpoint_pos_pub.publish(setpoint_raw);

    for (int i = 100; ros::ok() && i > 0; --i) {
        mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }

    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    bool is_offboard_enabled_once = false;

    ros::Time last_request = ros::Time::now();
    while (ros::ok()) {
        if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)) && !is_offboard_enabled_once) {
            if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent) {
                is_offboard_enabled_once = true;
                ROS_INFO("Offboard enabled");
                last_request = ros::Time::now();
            }
        } else {
            if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0))) {
                if (arming_client.call(arm_cmd) && arm_cmd.response.success) {
                    ROS_INFO("Vehicle armed");
                    last_request = ros::Time::now();
                }
            }
        }
        if (fabs(local_pos.pose.pose.position.z - init_position_z_take_off - ALTITUDE) < 0.25) {
            if (ros::Time::now() - last_request > ros::Duration(2.0)) {
                break;
            }
        }
        if (ros::Time::now() - last_request > ros::Duration(8.0)) {
            break;
        }

        setpoint_raw.type_mask = 1 + 2 /*+ 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 */+ 2048;
        setpoint_raw.coordinate_frame = 1;
        setpoint_raw.position.x = init_position_x_take_off + 0;
        setpoint_raw.position.y = init_position_y_take_off + 0;
        setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
        setpoint_raw.yaw = init_yaw_take_off;
        mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }

    while (ros::ok()) {
        pid_control();
        setpoint_raw.position.z = init_position_z_take_off + ALTITUDE;
        setpoint_raw.yaw = init_yaw_take_off;
        mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }
}

