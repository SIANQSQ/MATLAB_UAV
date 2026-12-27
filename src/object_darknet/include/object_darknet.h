#ifndef __OBJECT_DARKNET_H__ 
#define __OBJECT_DARKNET_H__

// C++ Standard Library
#include <iostream>
#include <string>

// ROS headers
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <geometry_msgs/PointStamped.h>
#include <darknet_ros_msgs/BoundingBoxes.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include "tf/transform_datatypes.h"
#include "tf/transform_listener.h"

// OpenCV
#include <opencv2/opencv.hpp>

class MoveObject {
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_color;
    
    ros::Subscriber object_sub_;
    ros::Subscriber camera_info_sub_;
    ros::Publisher position_pub;
    
    sensor_msgs::CameraInfo camera_info;
    cv::Mat color_image;
    cv::Mat depth_image = cv::Mat::zeros(480, 640, CV_16UC1);
    cv::Point mouse_pos = cv::Point(0, 0);
    
    actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> move_base;
    tf::TransformListener listener;
    
    bool detect_object;
    bool get_object_position;
    geometry_msgs::PoseStamped object_pose_tmp;

public:
    MoveObject();
    ~MoveObject();
    bool move_finish;
    
    void ObjectCallback(const darknet_ros_msgs::BoundingBoxes &object_tmp);
    void cameraInfoCb(const sensor_msgs::CameraInfo &msg);
    void imageColorCb(const sensor_msgs::ImageConstPtr &msg);
};

#endif // __OBJECT_DARKNET_H__