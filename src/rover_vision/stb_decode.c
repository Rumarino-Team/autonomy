#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#include "stb_image.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static int decode_jpeg(const uint8_t *jpg, int jpg_len, uint8_t *bgr, size_t cap, uint32_t *width_out, uint32_t *height_out) {
    int w = 0;
    int h = 0;
    int comp = 0;
    unsigned char *rgb = stbi_load_from_memory(jpg, jpg_len, &w, &h, &comp, 3);
    if (!rgb || w <= 0 || h <= 0)
        return 0;
    const size_t pixels = (size_t)w * (size_t)h;
    if (pixels * 3 > cap) {
        stbi_image_free(rgb);
        return 0;
    }
    for (size_t i = 0; i < pixels; ++i) {
        const size_t o = i * 3;
        bgr[o] = rgb[o + 2];
        bgr[o + 1] = rgb[o + 1];
        bgr[o + 2] = rgb[o];
    }
    stbi_image_free(rgb);
    *width_out = (uint32_t)w;
    *height_out = (uint32_t)h;
    return 1;
}

// This camera prefixes a broken JPEG header. The picture starts at a later SOI marker.
int rover_jpeg_to_bgr(const uint8_t *jpg, size_t jpg_len, uint8_t *bgr, size_t cap, uint32_t *width_out, uint32_t *height_out) {
    if (!jpg || jpg_len < 4 || jpg_len > 0x7fffffff || !bgr || !width_out || !height_out)
        return 0;
    for (size_t i = 0; i + 3 < jpg_len; ++i) {
        if (jpg[i] != 0xff || jpg[i + 1] != 0xd8)
            continue;
        if (decode_jpeg(jpg + i, (int)(jpg_len - i), bgr, cap, width_out, height_out))
            return 1;
    }
    return 0;
}