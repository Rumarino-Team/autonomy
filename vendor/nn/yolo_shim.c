#include <stddef.h>
#include <stdint.h>

void net(float* input0, float* output0);

int autonomy_nn_yolo_ready(void) { return 1; }

/// Planar float NCHW in `input0` (1×3×640×640); raw YOLO tensor in `output0`.
void autonomy_nn_yolo_net(float* input0, float* output0) {
    net(input0, output0);
}

/// RGB8 row-major → NCHW float32 scaled to [0, 1]. Returns bytes written to `nchw`.
size_t autonomy_nn_yolo_pack_rgb(
    const uint8_t* rgb,
    size_t rgb_len,
    uint32_t width,
    uint32_t height,
    float* nchw,
    size_t nchw_floats
) {
    const size_t need = (size_t)3 * width * height;
    if (rgb_len < need || nchw_floats < need) return 0;
    const size_t plane = (size_t)width * height;
    for (uint32_t y = 0; y < height; y++) {
        for (uint32_t x = 0; x < width; x++) {
            const size_t px = (size_t)y * width + x;
            const size_t si = px * 3;
            nchw[px] = rgb[si] * (1.0f / 255.0f);
            nchw[plane + px] = rgb[si + 1] * (1.0f / 255.0f);
            nchw[2 * plane + px] = rgb[si + 2] * (1.0f / 255.0f);
        }
    }
    return need * sizeof(float);
}