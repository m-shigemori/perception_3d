#include "perception_3d/perception_3d_processor.hpp"

namespace perception_3d {

Perception3DProcessor::Perception3DProcessor() {}

void Perception3DProcessor::set_camera_info(const sensor_msgs::msg::CameraInfo::SharedPtr info) {
    model_.fromCameraInfo(info);
    info_ready_ = true;
}

bool Perception3DProcessor::is_ready() const {
    return info_ready_;
}

masa_interfaces::msg::ObjectDetection3D Perception3DProcessor::process_object(
    const masa_interfaces::msg::ObjectDetection & obj,
    const cv::Mat & depth_map,
    int search_radius) 
{
    masa_interfaces::msg::ObjectDetection3D obj_3d;
    obj_3d.class_name = obj.class_name;
    obj_3d.id = obj.id;
    obj_3d.score = obj.score;
    obj_3d.center.z = -1.0;

    int u_target = obj.bbox.center.x;
    int v_target = obj.bbox.center.y;

    if (!obj.mask.contour.empty()) {
        cv::Point2i dt_center = get_distance_transform_center(obj.mask, depth_map.cols, depth_map.rows);
        u_target = dt_center.x;
        v_target = dt_center.y;
    }

    float min_d = std::numeric_limits<float>::max();
    bool found_center = false;
    for (int v = v_target - search_radius; v <= v_target + search_radius; ++v) {
        for (int u = u_target - search_radius; u <= u_target + search_radius; ++u) {
            if (u >= 0 && u < depth_map.cols && v >= 0 && v < depth_map.rows) {
                float d;
                if (depth_map.type() == CV_16UC1) d = depth_map.at<uint16_t>(v, u) * 0.001f;
                else d = depth_map.at<float>(v, u);

                if (d > 0.0f && d < min_d) {
                    min_d = d;
                    found_center = true;
                }
            }
        }
    }

    if (found_center) {
        obj_3d.center = project_pixel_to_3d(u_target, v_target, min_d);
    }

    for (const auto & kpt : obj.keypoints) {
        int uk = kpt.point.x;
        int vk = kpt.point.y;
        float min_kd = std::numeric_limits<float>::max();
        bool found_kpt = false;
        for (int v = vk - search_radius; v <= vk + search_radius; ++v) {
            for (int u = uk - search_radius; u <= uk + search_radius; ++u) {
                if (u >= 0 && u < depth_map.cols && v >= 0 && v < depth_map.rows) {
                    float d;
                    if (depth_map.type() == CV_16UC1) d = depth_map.at<uint16_t>(v, u) * 0.001f;
                    else d = depth_map.at<float>(v, u);

                    if (d > 0.0f && d < min_kd) {
                        min_kd = d;
                        found_kpt = true;
                    }
                }
            }
        }

        if (found_kpt) {
            masa_interfaces::msg::KeyPoint3D k3d;
            k3d.name = kpt.name;
            k3d.score = kpt.score;
            k3d.point = project_pixel_to_3d(uk, vk, min_kd);
            obj_3d.keypoints.push_back(k3d);
        }
    }

    return obj_3d;
}

masa_interfaces::msg::Point3D Perception3DProcessor::project_pixel_to_3d(int u, int v, float depth) {
    cv::Point3d ray = model_.projectPixelTo3dRay(cv::Point2d(u, v));
    masa_interfaces::msg::Point3D p;
    p.x = ray.x * depth;
    p.y = ray.y * depth;
    p.z = depth;
    return p;
}

cv::Point2i Perception3DProcessor::get_distance_transform_center(const masa_interfaces::msg::Mask & mask, int width, int height) {
    cv::Mat binary_mask = cv::Mat::zeros(height, width, CV_8UC1);
    std::vector<cv::Point> polygon;
    for (const auto & p : mask.contour) polygon.push_back(cv::Point(p.x, p.y));
    if (polygon.size() < 3) return cv::Point2i(0, 0);
    cv::fillPoly(binary_mask, std::vector<std::vector<cv::Point>>{polygon}, cv::Scalar(255));
    cv::Mat dist;
    cv::distanceTransform(binary_mask, dist, cv::DIST_L2, 3);
    double max_val;
    cv::Point max_loc;
    cv::minMaxLoc(dist, nullptr, &max_val, nullptr, &max_loc);
    return max_loc;
}

}
