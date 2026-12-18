#ifndef MARKERS__HPP
#define MARKERS__HPP

#include <string>
#include <vector>
#include <rclcpp/time.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "reeman_.hpp"
#include "social_.hpp"
#include "waypoint_queue_.hpp"

using MarkerArray = visualization_msgs::msg::MarkerArray;

// waypoints stored on the Reeman base: green arrow + "name (type)" label
MarkerArray waypointMarkers(const std::vector<ReemanWaypoint>& wps, const double scale, const std::string& frame, const rclcpp::Time& stamp);

// RViz click queue: numbered arrows (current one yellow) joined by a line
MarkerArray queueMarkers(const WaypointQueue& q, const size_t current, const bool running, const std::string& frame, const rclcpp::Time& stamp);

// moving people: body cylinder + slow-down zone + stop zone
MarkerArray peopleMarkers(const std::vector<Track>& people, const double d_slow, const double d_stop, const std::string& frame, const rclcpp::Time& stamp);

#endif
