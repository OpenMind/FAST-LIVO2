/*
ROS 2 replacement for vikit_ros/camera_loader.h.

The camera intrinsics are read from the parameters of the given node (they are
provided by e.g. config/camera_pinhole.yaml, loaded as a parameter file).
*/

#ifndef VIKIT_CAMERA_LOADER_H_
#define VIKIT_CAMERA_LOADER_H_

#include <string>
#include <rclcpp/rclcpp.hpp>
#include <utils/ros_params.h>
#include <vikit/abstract_camera.h>
#include <vikit/equidistant_camera.h>
#include <vikit/pinhole_camera.h>

namespace vk
{
namespace camera_loader
{

/// Load a camera model from the parameters of `node`. Returns false when the
/// model is unknown or not specified.
inline bool loadFromRosParams(rclcpp::Node *node, vk::AbstractCamera *&cam)
{
  const std::string cam_model = ros_params::value<std::string>(node, "cam_model", "");
  const double cam_width = ros_params::value<double>(node, "cam_width", 0.0);
  const double cam_height = ros_params::value<double>(node, "cam_height", 0.0);
  const double scale = ros_params::value<double>(node, "scale", 1.0);
  const double cam_fx = ros_params::value<double>(node, "cam_fx", 0.0);
  const double cam_fy = ros_params::value<double>(node, "cam_fy", 0.0);
  const double cam_cx = ros_params::value<double>(node, "cam_cx", 0.0);
  const double cam_cy = ros_params::value<double>(node, "cam_cy", 0.0);

  if (cam_model == "Pinhole")
  {
    cam = new vk::PinholeCamera(cam_width, cam_height, scale, cam_fx, cam_fy, cam_cx, cam_cy, ros_params::value<double>(node, "cam_d0", 0.0),
                                ros_params::value<double>(node, "cam_d1", 0.0), ros_params::value<double>(node, "cam_d2", 0.0),
                                ros_params::value<double>(node, "cam_d3", 0.0), ros_params::value<double>(node, "cam_d4", 0.0));
    RCLCPP_INFO(node->get_logger(), "Loaded Pinhole camera model (%dx%d, scale %.3f)", cam->width(), cam->height(), scale);
    return true;
  }
  if (cam_model == "EquidistantCamera" || cam_model == "Equidistant" || cam_model == "Fisheye")
  {
    cam = new vk::EquidistantCamera(cam_width, cam_height, scale, cam_fx, cam_fy, cam_cx, cam_cy, ros_params::value<double>(node, "k1", 0.0),
                                    ros_params::value<double>(node, "k2", 0.0), ros_params::value<double>(node, "k3", 0.0),
                                    ros_params::value<double>(node, "k4", 0.0));
    RCLCPP_INFO(node->get_logger(), "Loaded Equidistant camera model (%dx%d, scale %.3f)", cam->width(), cam->height(), scale);
    return true;
  }

  RCLCPP_ERROR(node->get_logger(), "Camera model '%s' is not supported (expected 'Pinhole' or 'EquidistantCamera').", cam_model.c_str());
  cam = nullptr;
  return false;
}

} // namespace camera_loader
} // namespace vk

#endif // VIKIT_CAMERA_LOADER_H_
