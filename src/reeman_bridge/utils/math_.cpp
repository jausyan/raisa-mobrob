#include "math_.hpp"

double getHeading(const geometry_msgs::msg::Quaternion& q){
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    return atan2(siny_cosp, cosy_cosp);
}

void setHeading(geometry_msgs::msg::Quaternion& q, const double h_cmd){
    q.x = 0;
    q.y = 0;
    q.z = sin(h_cmd/2);
    q.w = cos(h_cmd/2);
}

double wrapAngle(const double a){
    return atan2(sin(a), cos(a));
}

double dist(const Vec2& a, const Vec2& b){
    return std::hypot(a.x - b.x, a.y - b.y);
}
