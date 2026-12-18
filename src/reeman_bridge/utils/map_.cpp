#include "map_.hpp"
#include <cmath>

nav_msgs::msg::OccupancyGrid gridFromReemanMap(const ReemanMap& m, const double scale, const std::string& frame){
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = frame;
    g.info.width = m.width;
    g.info.height = m.height;
    g.info.resolution = m.resolution;
    g.info.origin.position.x = m.origin_x * scale;
    g.info.origin.position.y = m.origin_y * scale;
    g.info.origin.orientation.w = 1.0;
    g.data.assign(static_cast<size_t>(m.width) * m.height, CELL_UNKNOWN);
    for (int row = 0; row < m.height; ++row)
        for (int col = 0; col < m.width; ++col) {
            const uint8_t* px = &m.rgb[(static_cast<size_t>(row) * m.width + col) * 3];
            int8_t v = CELL_UNKNOWN;
            if (px[0] < 80 && px[1] < 80 && px[2] < 80) v = CELL_OCCUPIED;
            else if (px[0] > 200 && px[1] > 200) v = CELL_FREE;
            g.data[static_cast<size_t>(m.height - 1 - row) * m.width + col] = v;
        }
    return g;
}

std::string checkGoalOnMap(const nav_msgs::msg::OccupancyGrid& g, const double x, const double y, const double clearance){
    const auto& i = g.info;
    const int w = static_cast<int>(i.width), h = static_cast<int>(i.height);
    int cx = static_cast<int>(std::floor((x - i.origin.position.x) / i.resolution));
    int cy = static_cast<int>(std::floor((y - i.origin.position.y) / i.resolution));
    if (cx < 0 || cy < 0 || cx >= w || cy >= h) return "goal is outside the map";
    int r = static_cast<int>(std::ceil(clearance / i.resolution));
    for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx) {
            int px = cx + dx, py = cy + dy;
            if (px < 0 || py < 0 || px >= w || py >= h) return "goal too close to the map edge";
            int8_t v = g.data[static_cast<size_t>(py) * w + px];
            if (v == CELL_OCCUPIED) return "goal is too close to a wall / obstacle";
            if (v < 0) return "goal is on unknown (unmapped) space";
        }
    return "";
}
