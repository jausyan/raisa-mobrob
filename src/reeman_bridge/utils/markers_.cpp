#include "markers_.hpp"
#include "math_.hpp"

using Marker = visualization_msgs::msg::Marker;

static MarkerArray cleared(){
    MarkerArray arr;
    Marker del;
    del.action = Marker::DELETEALL;
    arr.markers.push_back(del);
    return arr;
}

static void arrowPose(Marker& m, const double x, const double y, const double yaw){
    m.pose.position.x = x; m.pose.position.y = y;
    setHeading(m.pose.orientation, yaw);
}

MarkerArray waypointMarkers(const std::vector<ReemanWaypoint>& wps, const double scale, const std::string& frame, const rclcpp::Time& stamp){
    MarkerArray arr = cleared();
    int id = 0;
    for (const auto& w : wps) {
        Marker a;
        a.header.frame_id = frame; a.header.stamp = stamp; a.ns = "wp_arrow"; a.id = id;
        a.type = Marker::ARROW;
        arrowPose(a, w.x * scale, w.y * scale, w.theta);
        a.scale.x = 0.5; a.scale.y = 0.1; a.scale.z = 0.1;
        a.color.g = 1.0; a.color.b = 0.4; a.color.a = 1.0;
        arr.markers.push_back(a);
        Marker t = a;
        t.ns = "wp_text"; t.type = Marker::TEXT_VIEW_FACING;
        t.pose.position.z = 0.4; t.scale.z = 0.3;
        t.color.r = t.color.g = t.color.b = 1.0;
        t.text = w.name + " (" + w.type + ")";
        arr.markers.push_back(t);
        ++id;
    }
    return arr;
}

MarkerArray queueMarkers(const WaypointQueue& q, const size_t current, const bool running, const std::string& frame, const rclcpp::Time& stamp){
    MarkerArray arr = cleared();
    Marker line;
    line.header.frame_id = frame; line.header.stamp = stamp; line.ns = "wp_line"; line.id = 0;
    line.type = Marker::LINE_STRIP; line.pose.orientation.w = 1.0; line.scale.x = 0.05;
    line.color.r = 1.0; line.color.g = 0.8; line.color.a = 0.9;
    for (size_t i = 0; i < q.size(); ++i) {
        const Waypoint2D& w = q.at(i);
        bool cur = running && i == current;
        Marker m;
        m.header = line.header; m.ns = "wp_pt"; m.id = static_cast<int>(i);
        m.type = Marker::ARROW;
        arrowPose(m, w.x, w.y, w.yaw);
        m.scale.x = 0.5; m.scale.y = 0.12; m.scale.z = 0.12;
        m.color.a = 1.0; m.color.r = cur ? 1.0 : 0.1; m.color.g = cur ? 0.9 : 0.8; m.color.b = 0.2;
        arr.markers.push_back(m);
        Marker t = m;
        t.ns = "wp_num"; t.type = Marker::TEXT_VIEW_FACING;
        t.pose.position.z = 0.5; t.scale.z = 0.4;
        t.color.r = t.color.g = t.color.b = 1.0;
        t.text = std::to_string(i + 1);
        arr.markers.push_back(t);
        geometry_msgs::msg::Point p; p.x = w.x; p.y = w.y;
        line.points.push_back(p);
    }
    if (q.size() > 1) arr.markers.push_back(line);
    return arr;
}

MarkerArray peopleMarkers(const std::vector<Track>& people, const double d_slow, const double d_stop, const std::string& frame, const rclcpp::Time& stamp){
    MarkerArray arr = cleared();
    for (const auto& tr : people) {
        Marker m;
        m.header.frame_id = frame; m.header.stamp = stamp; m.ns = "people"; m.id = tr.id * 2;
        m.type = Marker::CYLINDER;
        m.pose.position.x = tr.pos.x; m.pose.position.y = tr.pos.y; m.pose.position.z = 0.4;
        m.pose.orientation.w = 1.0;
        m.scale.x = m.scale.y = 0.35; m.scale.z = 0.8;
        m.color.r = 1.0; m.color.g = 0.4; m.color.a = 1.0;
        arr.markers.push_back(m);
        m.id++; m.pose.position.z = 0.01;
        m.scale.x = m.scale.y = 2 * d_slow; m.scale.z = 0.01; m.color.a = 0.15;
        arr.markers.push_back(m);
        m.id += 1000;
        m.scale.x = m.scale.y = 2 * d_stop; m.color.g = 0.0; m.color.a = 0.3;
        arr.markers.push_back(m);
    }
    return arr;
}
