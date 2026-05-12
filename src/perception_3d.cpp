#include "perception_3d/perception_3d.hpp"
#include <tf2_eigen/tf2_eigen.hpp>

namespace perception_3d {

Perception3DNode::Perception3DNode(const rclcpp::NodeOptions & options)
: Node("perception_3d", options) {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    processor_ = std::make_unique<Perception3DProcessor>();

    setup_parameters();
    setup_interfaces();
}

void Perception3DNode::setup_parameters() {
    this->declare_parameter<bool>("display_params");
    this->declare_parameter<std::string>("depth_topic");
    this->declare_parameter<std::string>("camera_info_topic");
    this->declare_parameter<std::string>("target_frame");
    this->declare_parameter<bool>("enable_id");
    this->declare_parameter<int>("search_radius");

    this->get_parameter("display_params", display_params_);
    this->get_parameter("depth_topic", depth_topic_);
    this->get_parameter("camera_info_topic", camera_info_topic_);
    this->get_parameter("target_frame", target_frame_);
    this->get_parameter("enable_id", enable_id_);
    this->get_parameter("search_radius", search_radius_);

    if (display_params_) {
        RCLCPP_INFO(this->get_logger(), "display_params: %s", display_params_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "depth_topic: %s", depth_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "camera_info_topic: %s", camera_info_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "target_frame: %s", target_frame_.c_str());
        RCLCPP_INFO(this->get_logger(), "enable_id: %s", enable_id_ ? "true" : "false");
        RCLCPP_INFO(this->get_logger(), "search_radius: %d", search_radius_);
    }
}

void Perception3DNode::setup_interfaces() {
    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(camera_info_topic_, 10, std::bind(&Perception3DNode::camera_info_callback, this, std::placeholders::_1));
    depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(depth_topic_, 10, std::bind(&Perception3DNode::depth_callback, this, std::placeholders::_1));
    obj_sub_ = this->create_subscription<masa_interfaces::msg::ObjectDetectionArray>("/yolo_ros/objects", 10, std::bind(&Perception3DNode::obj_callback, this, std::placeholders::_1));
    kpt_sub_ = this->create_subscription<masa_interfaces::msg::ObjectDetectionArray>("/yolo_ros/keypoints", 10, std::bind(&Perception3DNode::kpt_callback, this, std::placeholders::_1));
    mask_sub_ = this->create_subscription<masa_interfaces::msg::ObjectDetectionArray>("/yolo_ros/masks", 10, std::bind(&Perception3DNode::mask_callback, this, std::placeholders::_1));

    obj_pub_ = this->create_publisher<masa_interfaces::msg::ObjectDetection3DArray>("/perception_3d/objects", 10);
    kpt_pub_ = this->create_publisher<masa_interfaces::msg::ObjectDetection3DArray>("/perception_3d/keypoints", 10);
    mask_pub_ = this->create_publisher<masa_interfaces::msg::ObjectDetection3DArray>("/perception_3d/masks", 10);
}

void Perception3DNode::camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    camera_optical_frame_ = msg->header.frame_id;
    processor_->set_camera_info(msg);
    camera_info_sub_.reset();
}

void Perception3DNode::depth_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    last_depth_msg_ = msg;
}

void Perception3DNode::obj_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg) {
    process_detections(msg, obj_pub_);
}

void Perception3DNode::kpt_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg) {
    process_detections(msg, kpt_pub_);
}

void Perception3DNode::mask_callback(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg) {
    process_detections(msg, mask_pub_);
}

void Perception3DNode::process_detections(const masa_interfaces::msg::ObjectDetectionArray::SharedPtr msg,
                                          rclcpp::Publisher<masa_interfaces::msg::ObjectDetection3DArray>::SharedPtr pub) {
    if (!last_depth_msg_ || !processor_->is_ready() || camera_optical_frame_.empty()) return;

    try {
        auto tf_target_to_cam = tf_buffer_->lookupTransform(target_frame_, camera_optical_frame_, tf2::TimePointZero);
        Eigen::Affine3d target_to_cam = tf2::transformToEigen(tf_target_to_cam);

        cv_bridge::CvImagePtr cv_depth = cv_bridge::toCvCopy(last_depth_msg_, last_depth_msg_->encoding);

        masa_interfaces::msg::ObjectDetection3DArray array_3d;
        array_3d.header = msg->header;
        array_3d.header.frame_id = target_frame_;

        for (const auto & obj : msg->objects) {
            auto obj_3d = processor_->process_object(obj, cv_depth->image, search_radius_);
            if (obj_3d.center.z <= 0.0f) continue;

            Eigen::Vector3d pos_c(obj_3d.center.x, obj_3d.center.y, obj_3d.center.z);
            Eigen::Vector3d pos_t = target_to_cam * pos_c;

            obj_3d.center.x = pos_t.x();
            obj_3d.center.y = pos_t.y();
            obj_3d.center.z = pos_t.z();

            std::string base_name = obj.class_name;
            if (enable_id_ && obj.id != -1) base_name += "_" + std::to_string(obj.id);

            geometry_msgs::msg::TransformStamped t_obj;
            t_obj.header.stamp = msg->header.stamp;
            t_obj.header.frame_id = target_frame_;
            t_obj.child_frame_id = base_name;
            t_obj.transform.translation.x = pos_t.x();
            t_obj.transform.translation.y = pos_t.y();
            t_obj.transform.translation.z = pos_t.z();
            t_obj.transform.rotation.w = 1.0;
            tf_broadcaster_->sendTransform(t_obj);

            for (auto & kpt : obj_3d.keypoints) {
                Eigen::Vector3d k_pos_c(kpt.point.x, kpt.point.y, kpt.point.z);
                Eigen::Vector3d k_pos_t = target_to_cam * k_pos_c;

                kpt.point.x = k_pos_t.x();
                kpt.point.y = k_pos_t.y();
                kpt.point.z = k_pos_t.z();

                geometry_msgs::msg::TransformStamped t_kpt;
                t_kpt.header.stamp = msg->header.stamp;
                t_kpt.header.frame_id = target_frame_;
                t_kpt.child_frame_id = base_name + "_" + kpt.name;
                t_kpt.transform.translation.x = k_pos_t.x();
                t_kpt.transform.translation.y = k_pos_t.y();
                t_kpt.transform.translation.z = k_pos_t.z();
                t_kpt.transform.rotation.w = 1.0;
                tf_broadcaster_->sendTransform(t_kpt);
            }

            array_3d.objects.push_back(obj_3d);
        }
        if (!array_3d.objects.empty()) pub->publish(array_3d);
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "TF error: %s", ex.what());
    }
}

}

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<perception_3d::Perception3DNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
