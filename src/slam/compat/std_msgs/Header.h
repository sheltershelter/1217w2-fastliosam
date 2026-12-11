#pragma once

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>

namespace std_msgs
{
using Bool = msg::Bool;
using Header = msg::Header;
using BoolConstPtr = msg::Bool::ConstSharedPtr;
using BoolPtr = msg::Bool::SharedPtr;
using HeaderConstPtr = msg::Header::ConstSharedPtr;
using HeaderPtr = msg::Header::SharedPtr;
}  // namespace std_msgs
