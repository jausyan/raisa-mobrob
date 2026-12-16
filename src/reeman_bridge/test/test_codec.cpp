#include <gtest/gtest.h>
#include "codec_.hpp"

TEST(codec, base64) {
  auto v = b64decode("SGVsbG8=");
  EXPECT_EQ(std::string(v.begin(), v.end()), "Hello");
}
TEST(codec, badPngRejected) {
  int w, h; std::vector<uint8_t> rgb;
  EXPECT_FALSE(decodePng({1, 2, 3, 4}, w, h, rgb));
}
