#pragma once
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/aruco.hpp>
#include <vector>
#include <string>
#include <memory>


struct CameraModel
{
cv::Mat K; // 3x3
cv::Mat D; // distortion (k1, k2, p1, p2, [k3, ...])
cv::Mat R; // 3x3 (unused)
cv::Mat P; // 3x4 (unused)
std::string frame_id;
bool valid{false};
};


class ArucoDetectorNode : public rclcpp::Node
{
public:
ArucoDetectorNode();
void initializeImageTransport();

private:
void imageCb(const sensor_msgs::msg::Image::ConstSharedPtr &msg);
void camInfoCb(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info);


void publishDetections(const std_msgs::msg::Header &header,
const std::vector<int> &ids,
const std::vector<std::vector<cv::Point2f>> &corners,
const std::vector<cv::Vec3d> &rvecs,
const std::vector<cv::Vec3d> &tvecs,
cv::Mat &debug_img);


std::unique_ptr<image_transport::ImageTransport> image_transport_;
image_transport::Subscriber image_sub_;
rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;

image_transport::Publisher debug_pub_;
rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_array_pub_;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_single_;


std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;


CameraModel cam_;


// Parameters
double marker_length_m_; // physical side length in meters
std::string camera_topic_;
std::string camera_info_topic_;
std::string camera_frame_;
std::string base_frame_;
int dictionary_id_;
bool publish_tf_;
bool publish_markers_;
bool publish_debug_image_;
};