#include "object_darknet.h"

bool temp_detect_object = false;

MoveObject::MoveObject() 
    : it_(nh_)
    , detect_object(false)
    , move_finish(false)
    , move_base("move_base", true)
{
    position_pub = nh_.advertise<geometry_msgs::PointStamped>("object_position", 20);   
    object_sub_ = nh_.subscribe("/darknet_ros/bounding_boxes", 1, &MoveObject::ObjectCallback, this);
    image_sub_color = it_.subscribe("/camera/rgb/image_raw", 1, &MoveObject::imageColorCb, this);
    camera_info_sub_ = nh_.subscribe("/camera/rgb/camera_info", 1, &MoveObject::cameraInfoCb, this);
}

MoveObject::~MoveObject()
{
    ROS_INFO("delete the class");
}

void MoveObject::cameraInfoCb(const sensor_msgs::CameraInfo &msg)
{
    camera_info = msg;
}

std::string frame_id = "no object";
void MoveObject::ObjectCallback(const darknet_ros_msgs::BoundingBoxes &object_tmp)
{
    std::string object_class = object_tmp.bounding_boxes[0].Class;
    detect_object = true;
    frame_id = object_tmp.bounding_boxes[0].Class;
    
    mouse_pos.x = (object_tmp.bounding_boxes[0].xmin + object_tmp.bounding_boxes[0].xmax) / 2;
    mouse_pos.y = (object_tmp.bounding_boxes[0].ymin + object_tmp.bounding_boxes[0].ymax) / 2;
    
    if(mouse_pos.x != 0) {
        detect_object = true;
    }
}

int count_no_object = 0;
void MoveObject::imageColorCb(const sensor_msgs::ImageConstPtr &msg)
{
    if (detect_object) {
        detect_object = false;
        count_no_object = 0;
        get_object_position = true;
        
        object_pose_tmp.header.frame_id = frame_id;
        object_pose_tmp.header.stamp = ros::Time::now();
        object_pose_tmp.pose.position.x = mouse_pos.x;
        object_pose_tmp.pose.position.y = mouse_pos.y;
        object_pose_tmp.pose.orientation = tf::createQuaternionMsgFromYaw(0);
        position_pub.publish(object_pose_tmp);    
    } else {
        count_no_object++;
        if(count_no_object >= 10) {
            count_no_object = 0;
            get_object_position = false;
            
            object_pose_tmp.header.frame_id = "camera_color_optical_frame";
            object_pose_tmp.header.stamp = ros::Time::now();
            object_pose_tmp.pose.position = geometry_msgs::Point();
            object_pose_tmp.pose.orientation = tf::createQuaternionMsgFromYaw(0);
            position_pub.publish(object_pose_tmp);    
            ROS_INFO("No object detected");
        }
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "object_darknet");
    MoveObject moveobject;
    while (ros::ok())
    {
        ros::spinOnce();
    }
    return 0;
}
