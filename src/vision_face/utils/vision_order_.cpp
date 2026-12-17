#include "vision_order_.hpp"

#include <algorithm>
#include <cctype>

namespace {
std::string normalize(const std::string &s) {
    const auto a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    const auto b = s.find_last_not_of(" \t\r\n");
    std::string u = s.substr(a, b - a + 1);
    std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) { return std::toupper(c); });
    return u;
}
bool starts(const std::string &s, const char *p) { return s.rfind(p, 0) == 0; }
}  // namespace

VisionOrder parseVisionOrder(const std::string &text) {
    const std::string c = normalize(text);
    VisionOrder o;
    auto set = [&](VisionMode m) { o.kind = VisionOrder::Kind::SET; o.mode = m; return o; };
    if (starts(c, "RAISA-GO:VISION-FACE") || starts(c, "VISION:FACE")) return set(VisionMode::FACE);
    if (starts(c, "RAISA-GO:VISION-HAND") || starts(c, "VISION:HAND")) return set(VisionMode::HAND);
    if (starts(c, "RAISA-GO:VISION-PAUSE") || starts(c, "VISION:PAUSE") || starts(c, "MISSION-DONE")) return set(VisionMode::PAUSE);
    if (starts(c, "RAISA-GO:VISION-")) return o;                          // a mode we do not know: not an order
    if (starts(c, "RAISA-GO")) { o.kind = VisionOrder::Kind::START; return o; }
    return o;
}

const char *visionModeName(VisionMode m) {
    switch (m) {
        case VisionMode::PAUSE: return "PAUSE";
        case VisionMode::HAND: return "HAND";
        default: return "FACE";
    }
}
