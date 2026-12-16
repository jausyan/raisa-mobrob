#ifndef MAP__HPP
#define MAP__HPP

#include <string>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "reeman_.hpp"

constexpr int8_t CELL_UNKNOWN = -1;
constexpr int8_t CELL_FREE = 0;
constexpr int8_t CELL_OCCUPIED = 100;

// Reeman PNG map -> OccupancyGrid (rows flipped: image is top-down, grid is bottom-up). `scale` converts reeman units to metres.
nav_msgs::msg::OccupancyGrid gridFromReemanMap(const ReemanMap& m, const double scale, const std::string& frame);

// "" if a robot centred at (x,y) has `clearance` metres of known free space around it, otherwise the reason it does not.
std::string checkGoalOnMap(const nav_msgs::msg::OccupancyGrid& g, const double x, const double y, const double clearance);

#endif
