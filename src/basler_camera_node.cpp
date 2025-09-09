#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include <pylon/PylonIncludes.h>

#include <memory>
#include <string>
#include <thread>
#include <cstring>

class BaslerCameraNode : public rclcpp::Node
{
public:
BaslerCameraNode() : rclcpp::Node("basler_camera"),
camera_info_manager_(std::make_shared<camera_info_manager::CameraInfoManager>(this))
{
// Parameters
this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
this->declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
this->declare_parameter<std::string>("camera_frame", "basler_optical_frame");
this->declare_parameter<std::string>("device_serial", "");
this->declare_parameter<std::string>("camera_name", "basler");
this->declare_parameter<std::string>("camera_info_url", "");
this->declare_parameter<double>("target_fps", 30.0);

image_topic_ = this->get_parameter("image_topic").as_string();
camera_info_topic_ = this->get_parameter("camera_info_topic").as_string();
camera_frame_ = this->get_parameter("camera_frame").as_string();
device_serial_ = this->get_parameter("device_serial").as_string();
camera_name_ = this->get_parameter("camera_name").as_string();
camera_info_url_ = this->get_parameter("camera_info_url").as_string();
target_fps_ = this->get_parameter("target_fps").as_double();

// CameraInfoManager setup
camera_info_manager_->setCameraName(camera_name_);
if (!camera_info_url_.empty())
{
bool loaded = camera_info_manager_->loadCameraInfo(camera_info_url_);
RCLCPP_INFO(this->get_logger(), "Camera info loaded from '%s': %s",
camera_info_url_.c_str(), loaded ? "true" : "false");
}

// Publishers
image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(image_topic_, 10);
camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(camera_info_topic_, 10);

// Initialize Pylon
Pylon::PylonInitialize();

try
{
Pylon::CTlFactory& tlFactory = Pylon::CTlFactory::GetInstance();
Pylon::DeviceInfoList_t devices;
tlFactory.EnumerateDevices(devices);
if (devices.empty())
{
throw std::runtime_error("No Basler cameras found");
}

camera_ = std::make_unique<Pylon::CInstantCamera>();
if (device_serial_.empty())
{
camera_->Attach(tlFactory.CreateFirstDevice());
}
else
{
bool attached = false;
for (const auto& di : devices)
{
std::string serial;
if (di.IsSerialNumberAvailable()) serial = di.GetSerialNumber().c_str();
if (serial == device_serial_)
{
camera_->Attach(tlFactory.CreateDevice(di));
attached = true;
break;
}
}
if (!attached) throw std::runtime_error("Requested serial not found: " + device_serial_);
}

camera_->Open();

// Start grabbing
camera_->StartGrabbing(Pylon::GrabStrategy_LatestImageOnly);

grab_thread_ = std::thread([this]() {
Pylon::CImageFormatConverter format_converter;
format_converter.OutputPixelFormat = Pylon::PixelType_BGR8packed;
format_converter.OutputBitAlignment = Pylon::OutputBitAlignment_MsbAligned;
Pylon::CGrabResultPtr grab_result;
Pylon::CPylonImage pylon_image;

rclcpp::Rate rate(target_fps_ > 1.0 ? target_fps_ : 30.0);

while (rclcpp::ok() && camera_ && camera_->IsGrabbing())
{
try
{
if (!camera_->RetrieveResult(1000, grab_result, Pylon::TimeoutHandling_ThrowException))
{
continue;
}
if (!grab_result->GrabSucceeded())
{
continue;
}

format_converter.Convert(pylon_image, grab_result);

const uint32_t width = pylon_image.GetWidth();
const uint32_t height = pylon_image.GetHeight();
const size_t step = static_cast<size_t>(width) * 3;
const size_t image_size = step * static_cast<size_t>(height);

auto image_msg = std::make_shared<sensor_msgs::msg::Image>();
image_msg->header.stamp = this->get_clock()->now();
image_msg->header.frame_id = camera_frame_;
image_msg->height = height;
image_msg->width = width;
image_msg->encoding = sensor_msgs::image_encodings::BGR8;
image_msg->is_bigendian = false;
image_msg->step = static_cast<uint32_t>(step);
image_msg->data.resize(image_size);
std::memcpy(image_msg->data.data(), pylon_image.GetBuffer(), image_size);

sensor_msgs::msg::CameraInfo camera_info = camera_info_manager_->getCameraInfo();
camera_info.header = image_msg->header;
camera_info.height = image_msg->height;
camera_info.width = image_msg->width;

image_pub_->publish(*image_msg);
camera_info_pub_->publish(camera_info);

rate.sleep();
}
catch (const Pylon::GenericException& e)
{
RCLCPP_WARN(this->get_logger(), "Pylon exception: %s", e.GetDescription());
}
}
});
}
catch (const std::exception& ex)
{
RCLCPP_ERROR(this->get_logger(), "Basler initialization failed: %s", ex.what());
}
}

~BaslerCameraNode() override
{
try
{
if (grab_thread_.joinable()) grab_thread_.join();
}
catch (...)
{
}
if (camera_ && camera_->IsOpen()) {
  try { camera_->Close(); } catch(...) {}
}
Pylon::PylonTerminate();
}

private:
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;

std::thread grab_thread_;
std::unique_ptr<Pylon::CInstantCamera> camera_;

std::string image_topic_;
std::string camera_info_topic_;
std::string camera_frame_;
std::string device_serial_;
std::string camera_name_;
std::string camera_info_url_;
double target_fps_;
};

int main(int argc, char** argv)
{
rclcpp::init(argc, argv);
auto node = std::make_shared<BaslerCameraNode>();
rclcpp::spin(node);
rclcpp::shutdown();
return 0;
}


