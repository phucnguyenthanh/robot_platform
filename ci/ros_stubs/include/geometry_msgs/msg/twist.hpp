#pragma once
#include <memory>
namespace geometry_msgs { namespace msg {
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Twist { using ConstSharedPtr = std::shared_ptr<const Twist>; Vector3 linear, angular; }; } }
