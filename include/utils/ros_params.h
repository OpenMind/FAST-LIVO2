/*
Small helpers to read ROS 2 node parameters with the same ergonomics as the
ROS 1 `nh.param<T>(name, value, default)` calls this project used to make.

Parameters are declared with dynamic typing so that a YAML file may write e.g.
`outlier_threshold: 1000` (integer) for a parameter used as a double, which the
strictly typed declaration would otherwise reject.
*/

#ifndef UTILS_ROS_PARAMS_H
#define UTILS_ROS_PARAMS_H

#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace ros_params
{

inline rclcpp::Parameter declareDynamic(rclcpp::Node *node, const std::string &name, const rclcpp::ParameterValue &default_value)
{
  if (!node->has_parameter(name))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node->declare_parameter(name, default_value, descriptor);
  }
  return node->get_parameter(name);
}

inline void get(rclcpp::Node *node, const std::string &name, bool &value, bool default_value)
{
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_value));
  value = (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) ? p.as_bool() : default_value;
}

inline void get(rclcpp::Node *node, const std::string &name, int &value, int default_value)
{
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_value));
  switch (p.get_type())
  {
  case rclcpp::ParameterType::PARAMETER_INTEGER: value = static_cast<int>(p.as_int()); break;
  case rclcpp::ParameterType::PARAMETER_DOUBLE: value = static_cast<int>(p.as_double()); break;
  case rclcpp::ParameterType::PARAMETER_BOOL: value = p.as_bool() ? 1 : 0; break;
  default: value = default_value; break;
  }
}

inline void get(rclcpp::Node *node, const std::string &name, double &value, double default_value)
{
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_value));
  switch (p.get_type())
  {
  case rclcpp::ParameterType::PARAMETER_DOUBLE: value = p.as_double(); break;
  case rclcpp::ParameterType::PARAMETER_INTEGER: value = static_cast<double>(p.as_int()); break;
  default: value = default_value; break;
  }
}

inline void get(rclcpp::Node *node, const std::string &name, std::string &value, const std::string &default_value)
{
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_value));
  value = (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) ? p.as_string() : default_value;
}

inline void get(rclcpp::Node *node, const std::string &name, std::vector<double> &value, const std::vector<double> &default_value)
{
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_value));
  switch (p.get_type())
  {
  case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: value = p.as_double_array(); break;
  case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
  {
    const std::vector<int64_t> ints = p.as_integer_array();
    value.assign(ints.begin(), ints.end());
    break;
  }
  default: value = default_value; break;
  }
}

inline void get(rclcpp::Node *node, const std::string &name, std::vector<int> &value, const std::vector<int> &default_value)
{
  std::vector<int64_t> default_64(default_value.begin(), default_value.end());
  const rclcpp::Parameter p = declareDynamic(node, name, rclcpp::ParameterValue(default_64));
  switch (p.get_type())
  {
  case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
  {
    const std::vector<int64_t> ints = p.as_integer_array();
    value.assign(ints.begin(), ints.end());
    break;
  }
  case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
  {
    const std::vector<double> doubles = p.as_double_array();
    value.assign(doubles.begin(), doubles.end());
    break;
  }
  default: value = default_value; break;
  }
}

/// Convenience wrapper returning the value instead of writing it out.
template <typename T> T value(rclcpp::Node *node, const std::string &name, const T &default_value)
{
  T out = default_value;
  get(node, name, out, default_value);
  return out;
}

} // namespace ros_params

#endif // UTILS_ROS_PARAMS_H
