#ifndef CODEC__HPP
#define CODEC__HPP

#include <cstdint>
#include <string>
#include <vector>

// base64 -> bytes (skips '=' and whitespace)
std::vector<uint8_t> b64decode(const std::string& in);

// PNG held in memory -> packed RGB (w*h*3 bytes, row 0 = top). false if the data is not a valid PNG.
bool decodePng(const std::vector<uint8_t>& data, int& w, int& h, std::vector<uint8_t>& rgb);

#endif
