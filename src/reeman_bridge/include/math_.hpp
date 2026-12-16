#ifndef MATH__HPP
#define MATH__HPP

#include <cmath>
#include <geometry_msgs/msg/quaternion.hpp>

#ifndef DEG2RAD
#define DEG2RAD (M_PI / 180.0)
#endif
#ifndef RAD2DEG
#define RAD2DEG (180.0 / M_PI)
#endif

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

// yaw of a planar quaternion (same helper names as robotX/control math_)
double getHeading(const geometry_msgs::msg::Quaternion& q);

void setHeading(geometry_msgs::msg::Quaternion& q, const double h_cmd);

// wrap to (-pi, pi]
double wrapAngle(const double a);

double dist(const Vec2& a, const Vec2& b);

#endif
