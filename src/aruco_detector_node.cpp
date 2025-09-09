#include <aruco_basler/aruco_detector.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

ArucoDetectorNode::ArucoDetectorNode() : Node("aruco_detector")
{
    // Declare parameters
    this->declare_parameter("marker_length_m", 0.05);
    this->declare_parameter("dictionary_id", 0);
    this->declare_parameter("camera_topic", "/camera/image_raw");
    this->declare_parameter("camera_info_topic", "/camera/camera_info");
    this->declare_parameter("camera_frame", "basler_optical_frame");
    this->declare_parameter("base_frame", "camera_link");
    this->declare_parameter("publish_tf", true);
    this->declare_parameter("publish_markers", true);
    this->declare_parameter("publish_debug_image", true);

    // Get parameters
    marker_length_m_ = this->get_parameter("marker_length_m").as_double();
    dictionary_id_ = this->get_parameter("dictionary_id").as_int();
    camera_topic_ = this->get_parameter("camera_topic").as_string();
    camera_info_topic_ = this->get_parameter("camera_info_topic").as_string();
    camera_frame_ = this->get_parameter("camera_frame").as_string();
    base_frame_ = this->get_parameter("base_frame").as_string();
    publish_tf_ = this->get_parameter("publish_tf").as_bool();
    publish_markers_ = this->get_parameter("publish_markers").as_bool();
    publish_debug_image_ = this->get_parameter("publish_debug_image").as_bool();

    // Create subscribers (image transport will be initialized later)
    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, 1,
        std::bind(&ArucoDetectorNode::camInfoCb, this, std::placeholders::_1));
    pose_array_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("poses", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("markers", 10);
    pose_pub_single_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose_first", 10);

    // Initialize TF broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

    RCLCPP_INFO(this->get_logger(), "ArUco detector initialized");
    RCLCPP_INFO(this->get_logger(), "Camera topic: %s", camera_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Camera info topic: %s", camera_info_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Marker length: %.3f m", marker_length_m_);
}

void ArucoDetectorNode::initializeImageTransport()
{
    // Initialize image transport after construction is complete
    image_transport_ = std::make_unique<image_transport::ImageTransport>(this->shared_from_this());
    
    // Create image subscriber
    image_sub_ = image_transport_->subscribe(camera_topic_, 1, 
        std::bind(&ArucoDetectorNode::imageCb, this, std::placeholders::_1));
    
    // Create debug image publisher
    if (publish_debug_image_) {
        debug_pub_ = image_transport_->advertise("debug_image", 1);
    }
}

void ArucoDetectorNode::camInfoCb(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info)
{
    if (cam_.valid) return; // Only process once

    // Extract camera intrinsics
    cam_.K = cv::Mat(3, 3, CV_64F);
    for (int i = 0; i < 9; i++) {
        cam_.K.at<double>(i / 3, i % 3) = info->k[i];
    }

    // Extract distortion coefficients
    cam_.D = cv::Mat(info->d.size(), 1, CV_64F);
    for (size_t i = 0; i < info->d.size(); i++) {
        cam_.D.at<double>(i) = info->d[i];
    }

    // Use frame_id from camera info if available, otherwise use parameter
    if (!info->header.frame_id.empty()) {
        cam_.frame_id = info->header.frame_id;
    } else {
        cam_.frame_id = camera_frame_;
    }

    cam_.valid = true;
    RCLCPP_INFO(this->get_logger(), "Camera calibration received");
}

void ArucoDetectorNode::imageCb(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
{
    if (!cam_.valid) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, 
            "Camera calibration not yet received");
        return;
    }

    // Convert ROS image to OpenCV
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    cv::Mat image = cv_ptr->image;
    cv::Mat debug_image = image.clone();

    // Get ArUco dictionary
    cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(dictionary_id_);
    cv::Ptr<cv::aruco::DetectorParameters> parameters = cv::aruco::DetectorParameters::create();

    // Detect markers
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(image, dictionary, corners, ids, parameters);

    if (ids.empty()) {
        // Publish empty results
        geometry_msgs::msg::PoseArray empty_poses;
        empty_poses.header = msg->header;
        pose_array_pub_->publish(empty_poses);
        
        if (publish_debug_image_) {
            cv_bridge::CvImage debug_msg;
            debug_msg.header = msg->header;
            debug_msg.encoding = sensor_msgs::image_encodings::BGR8;
            debug_msg.image = debug_image;
            debug_pub_.publish(debug_msg.toImageMsg());
        }
        return;
    }

    // Estimate poses
    std::vector<cv::Vec3d> rvecs, tvecs;
    cv::aruco::estimatePoseSingleMarkers(corners, marker_length_m_, cam_.K, cam_.D, rvecs, tvecs);

    // Publish detections
    publishDetections(msg->header, ids, corners, rvecs, tvecs, debug_image);
}

void ArucoDetectorNode::publishDetections(const std_msgs::msg::Header &header,
    const std::vector<int> &ids,
    const std::vector<std::vector<cv::Point2f>> &corners,
    const std::vector<cv::Vec3d> &rvecs,
    const std::vector<cv::Vec3d> &tvecs,
    cv::Mat &debug_img)
{
    geometry_msgs::msg::PoseArray pa;
    pa.header = header;
    pa.header.frame_id = cam_.frame_id;

    visualization_msgs::msg::MarkerArray marr;

    for (size_t i = 0; i < ids.size(); i++) {
        // Convert rotation vector to rotation matrix
        cv::Mat R;
        cv::Rodrigues(rvecs[i], R);

        // Create pose message
        geometry_msgs::msg::Pose pose;
        
        // Position
        pose.position.x = tvecs[i][0];
        pose.position.y = tvecs[i][1];
        pose.position.z = tvecs[i][2];

        // Convert rotation matrix to quaternion
        tf2::Matrix3x3 tf_rot(R.at<double>(0,0), R.at<double>(0,1), R.at<double>(0,2),
                             R.at<double>(1,0), R.at<double>(1,1), R.at<double>(1,2),
                             R.at<double>(2,0), R.at<double>(2,1), R.at<double>(2,2));
        tf2::Quaternion tf_quat;
        tf_rot.getRotation(tf_quat);
        pose.orientation = tf2::toMsg(tf_quat);

        pa.poses.push_back(pose);

        // Publish first pose as convenience topic
        if (i == 0) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = header;
            ps.header.frame_id = cam_.frame_id;
            ps.pose = pose;
            pose_pub_single_->publish(ps);
        }

        // Publish TF frame
        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped transform;
            transform.header = header;
            transform.header.frame_id = cam_.frame_id;
            transform.child_frame_id = "aruco_marker_" + std::to_string(ids[i]);
            transform.transform.translation.x = tvecs[i][0];
            transform.transform.translation.y = tvecs[i][1];
            transform.transform.translation.z = tvecs[i][2];
            transform.transform.rotation = pose.orientation;
            tf_broadcaster_->sendTransform(transform);
        }

        // Create visualization marker
        if (publish_markers_) {
            visualization_msgs::msg::Marker m;
            m.header = header;
            m.header.frame_id = cam_.frame_id;
            m.ns = "aruco";
            m.id = ids[i];
            m.type = visualization_msgs::msg::Marker::CUBE;
            m.action = visualization_msgs::msg::Marker::ADD;
            m.pose = pose;
            m.scale.x = marker_length_m_;
            m.scale.y = marker_length_m_;
            m.scale.z = 0.002; // thin plate
            m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 0.7f;
            marr.markers.push_back(m);
        }

        // Draw on debug image
        cv::aruco::drawDetectedMarkers(debug_img, corners, ids);
        cv::aruco::drawAxis(debug_img, cam_.K, cam_.D, rvecs[i], tvecs[i], marker_length_m_ * 0.5);
    }

    // Publish results
    pose_array_pub_->publish(pa);
    if (publish_markers_ && !marr.markers.empty()) {
        marker_pub_->publish(marr);
    }

    // Publish debug image
    if (publish_debug_image_) {
        cv_bridge::CvImage debug_msg;
        debug_msg.header = header;
        debug_msg.encoding = sensor_msgs::image_encodings::BGR8;
        debug_msg.image = debug_img;
        debug_pub_.publish(debug_msg.toImageMsg());
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArucoDetectorNode>();
    node->initializeImageTransport();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}