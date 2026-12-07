#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    unsigned char *data;
    int len;
    size_t cap;
} DynBuf;

static void buf_append(void *context, void *data, int size) {
    DynBuf *buf = (DynBuf *)context;
    if (size <= 0)
        return;
    size_t need = (size_t)buf->len + (size_t)size;
    if (need > buf->cap) {
        size_t cap = buf->cap ? buf->cap : 4096;
        while (cap < need)
            cap *= 2;
        unsigned char *next = (unsigned char *)realloc(buf->data, cap);
        if (!next)
            return;
        buf->data = next;
        buf->cap = cap;
    }
    memcpy(buf->data + buf->len, data, (size_t)size);
    buf->len += size;
}

static unsigned char *bgr_to_rgb(const uint8_t *bgr, int width, int height) {
    size_t pixels = (size_t)width * (size_t)height;
    unsigned char *rgb = (unsigned char *)malloc(pixels * 3);
    if (!rgb)
        return NULL;
    for (size_t i = 0; i < pixels; ++i) {
        rgb[i * 3] = bgr[i * 3 + 2];
        rgb[i * 3 + 1] = bgr[i * 3 + 1];
        rgb[i * 3 + 2] = bgr[i * 3];
    }
    return rgb;
}

int rover_write_jpeg(const uint8_t *bgr, int width, int height, int quality, unsigned char **out, int *len) {
    if (!bgr || width <= 0 || height <= 0 || !out || !len)
        return 0;
    unsigned char *rgb = bgr_to_rgb(bgr, width, height);
    if (!rgb)
        return 0;
    DynBuf buf = {0};
    int ok = stbi_write_jpg_to_func(buf_append, &buf, width, height, 3, rgb, quality);
    free(rgb);
    if (!ok)
        return 0;
    if (buf.len <= 0) {
        free(buf.data);
        return 0;
    }
    *out = buf.data;
    *len = buf.len;
    return 1;
}

int rover_write_png(const uint8_t *bgr, int width, int height, unsigned char **out, int *len) {
    if (!bgr || width <= 0 || height <= 0 || !out || !len)
        return 0;
    unsigned char *rgb = bgr_to_rgb(bgr, width, height);
    if (!rgb)
        return 0;
    int png_len = 0;
    unsigned char *png = stbi_write_png_to_mem(rgb, width * 3, width, height, 3, &png_len);
    free(rgb);
    if (!png || png_len <= 0)
        return 0;
    *out = png;
    *len = png_len;
    return 1;
}

void rover_free_buffer(unsigned char *buf) {
    free(buf);
}