#ifndef VISION_ORDER__HPP
#define VISION_ORDER__HPP

#include <string>

/**
 * Orders for the vision on the order topic (/vision/order, std_msgs/String), in the style of vision_geo (~/robotX):
 * trimmed and upper-cased, a message matches when it STARTS with the expected text, mode orders are "<PREFIX>:VISION-<MODE>".
 *
 *   RAISA-GO:VISION-FACE    face detection + servoing (the normal mode)
 *   RAISA-GO:VISION-HAND    hand classifier only: it detects and triggers, it never drives the base
 *   RAISA-GO:VISION-PAUSE   the frame is not processed: nothing is detected, the output is zeroed
 *   MISSION-DONE            same as PAUSE (as in vision_geo)
 *   RAISA-GO                start from idle: FACE when paused, ignored when already running (vision_geo behaviour)
 *   VISION:FACE | VISION:HAND | VISION:PAUSE   short aliases
 * Anything else (e.g. "ACK:...", unknown text) is not an order.
 */
enum class VisionMode { PAUSE, FACE, HAND };

struct VisionOrder {
    enum class Kind { NONE, SET, START } kind = Kind::NONE;
    VisionMode mode = VisionMode::FACE;     // SET: the mode to switch to
};

VisionOrder parseVisionOrder(const std::string &text);
const char *visionModeName(VisionMode m);

#endif
