#include "codec_.hpp"
#include <cstring>
#include <png.h>

std::vector<uint8_t> b64decode(const std::string& in){
    static const std::string T = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::vector<uint8_t> out;
    int val = 0, bits = -8;
    for (unsigned char c : in) {
        auto p = T.find(c);
        if (p == std::string::npos) continue;
        val = (val << 6) + static_cast<int>(p);
        bits += 6;
        if (bits >= 0) { out.push_back((val >> bits) & 0xFF); bits -= 8; }
    }
    return out;
}

bool decodePng(const std::vector<uint8_t>& data, int& w, int& h, std::vector<uint8_t>& rgb){
    png_image img;
    std::memset(&img, 0, sizeof img);
    img.version = PNG_IMAGE_VERSION;
    if (!png_image_begin_read_from_memory(&img, data.data(), data.size())) return false;
    img.format = PNG_FORMAT_RGB;
    w = img.width; h = img.height;
    rgb.resize(PNG_IMAGE_SIZE(img));
    if (!png_image_finish_read(&img, nullptr, rgb.data(), 0, nullptr)) { png_image_free(&img); return false; }
    png_image_free(&img);
    return true;
}
