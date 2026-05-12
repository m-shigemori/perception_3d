#ifndef PERCEPTION_3D_PERCEPTION_3D_HPP_
#define PERCEPTION_3D_PERCEPTION_3D_HPP_

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <masa_interfaces/msg/object_detection_array.hpp>
#include <masa_interfaces/msg/object_detection3_d_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "perception_3d/perception_3d_processor.hpp"

namespace perception_3d {

class Perception3DNode : public rclcpp::Node {
public:
    explicit Perception3DNode(const rclcpp::NodeOptions & options);

private:
    void setup_parameters();
    void setup_interfaces();

    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void obj_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg);
    void kpt_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg);
    void mask_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg);

    void process_detections(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg, 
                            rclcpp::Publisher<masa_interfaces::msg::ObjectDetection3DArray>::SharedPtr pub);

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<masa_interfaces::msg::ObjectDetectionArray>::SharedPtr obj_sub_;
    rclcpp::Subscription<masa_interfaces::msg::ObjectDetectionArray>::SharedPtr kpt_sub_;
    rclcpp::Subscription<masa_interfaces::msg::ObjectDetectionArray>::SharedPtr mask_sub_;

    rclcpp::Publisher<masa_interfaces::msg::ObjectDetection3DArray>::SharedPtr obj_pub_;
    rclcpp::Publisher<masa_interfaces::msg::ObjectDetection3DArray>::SharedPtr kpt_pub_;
    rclcpp::Publisher<masa_interfaces::msg::ObjectDetection3DArray>::SharedPtr mask_pub_;

    std::unique_ptr<Perception3DProcessor> processor_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    sensor_msgs::msg::Image::SharedPtr last_depth_msg_;
    std::string camera_optical_frame_;

    std::string camera_info_topic_;
    std::string depth_topic_;
    std::string target_frame_;
    bool display_params_;
    bool enable_id_;
    int search_radius_;
};

}

#endif
