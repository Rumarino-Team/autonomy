#pragma once
#include <cstddef>

bool video_sender_start(const char *destination, int width, int height, int fps, int bitrate_kbps);
bool video_sender_submit(const unsigned char *bgra, size_t stride_bytes, int width, int height);
void video_sender_stop();
