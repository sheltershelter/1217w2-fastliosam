#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <rclcpp/rclcpp.hpp>

namespace parameter_policy
{
template<typename T>
T startup(const rclcpp::Node::SharedPtr & node, const std::string & name, const T & value)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Startup only; change YAML and restart this node.";
  const auto result = node->declare_parameter<T>(name, value, descriptor);
  const auto parameter = node->get_parameter(name);
  if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
      !std::isfinite(parameter.as_double()))
    throw std::runtime_error(name + " must be finite");
  return result;
}

inline void reject_unused_overrides(const rclcpp::Node::SharedPtr & node)
{
  for (const auto & entry : node->get_node_parameters_interface()->get_parameter_overrides()) {
    if (!node->has_parameter(entry.first)) {
      throw std::runtime_error("Unused or removed parameter: " + entry.first +
        "; update the node's YAML section (parameters are not silently ignored).");
    }
  }
}
}  // namespace parameter_policy
