#ifndef PERCEPTION_3D_PERCEPTION_3D_PROCESSOR_H_
#define PERCEPTION_3D_PERCEPTION_3D_PROCESSOR_H_

#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.hpp>
#include <image_geometry/pinhole_camera_model.hpp>
#include <opencv2/opencv.hpp>

#include <masa_interfaces/msg/object_detection.hpp>
#include <masa_interfaces/msg/object_detection3_d.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

namespace perception_3d {

class Perception3DProcessor {
public:
    Perception3DProcessor();

    void set_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr info);
    bool is_ready() const;

    masa_interfaces::msg::ObjectDetection3D process_object(
        const masa_interfaces::msg::ObjectDetection & obj,
        const cv::Mat & depth_map,
        int search_radius);

private:
    masa_interfaces::msg::Point3D project_pixel_to_3d(int u, int v, float depth);
    cv::Point2i get_distance_transform_center(const masa_interfaces::msg::Mask & mask, int width, int height);

    image_geometry::PinholeCameraModel model_;
    bool info_ready_ = false;
};

}

#endif
