#include "video_sender.hpp"
#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <arpa/inet.h>
#include <cstdio>
#include <cstring>
#include <string>

namespace {
GstElement *pipeline = nullptr;
GstElement *source = nullptr;
GstBus *bus = nullptr;
int frame_width = 0;
int frame_height = 0;

bool parse_destination(const char *destination, std::string *host, unsigned int *port) {
  const std::string text(destination ? destination : "");
  const auto colon = text.rfind(':');
  if (colon == std::string::npos) return false;
  const auto ip = text.substr(0, colon);
  in_addr address{};
  if (inet_pton(AF_INET, ip.c_str(), &address) != 1) return false;
  const auto digits = text.substr(colon + 1);
  if (digits.empty() || digits.size() > 5 || digits.find_first_not_of("0123456789") != std::string::npos)
    return false;
  const unsigned long n = std::stoul(digits);
  if (n == 0 || n > 65535) return false;
  *host = ip;
  *port = static_cast<unsigned int>(n);
  return true;
}

void check_for_errors() {
  GstMessage *message = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
  if (!message) return;
  GError *error = nullptr;
  gst_message_parse_error(message, &error, nullptr);
  std::fprintf(stderr, "[video] sender stopped: %s\n", error ? error->message : "pipeline error");
  if (error) g_error_free(error);
  gst_message_unref(message);
  video_sender_stop();
}
} // namespace

bool video_sender_start(const char *destination, int width, int height, int fps, int bitrate_kbps) {
  video_sender_stop();
  std::string host;
  unsigned int port = 0;
  if (!parse_destination(destination, &host, &port)) {
    std::fputs("[video] destination must be IPv4:port\n", stderr);
    return false;
  }
  if (width <= 0 || height <= 0 || fps <= 0 || bitrate_kbps <= 0) {
    std::fputs("[video] invalid size, fps, or bitrate\n", stderr);
    return false;
  }
  GError *error = nullptr;
  if (!gst_init_check(nullptr, nullptr, &error)) {
    std::fprintf(stderr, "[video] cannot initialize GStreamer: %s\n", error ? error->message : "unknown error");
    if (error) g_error_free(error);
    return false;
  }

  // one waiting frame at most: a newer frame replaces it, so memory stays bounded
  const std::string description =
      "appsrc name=frames is-live=true format=time do-timestamp=true block=false "
      "max-buffers=1 max-bytes=0 leaky-type=downstream "
      "caps=video/x-raw,format=BGRA,width=" + std::to_string(width) +
      ",height=" + std::to_string(height) + ",framerate=" + std::to_string(fps) + "/1 ! "
      "videoconvert ! video/x-raw,format=I420 ! "
      "x264enc tune=zerolatency speed-preset=superfast threads=2 bitrate=" + std::to_string(bitrate_kbps) +
      " key-int-max=" + std::to_string(fps * 2) + " ! "
      "rtph264pay pt=96 config-interval=-1 mtu=1200 ! "
      "udpsink host=" + host + " port=" + std::to_string(port) + " sync=false async=false";

  pipeline = gst_parse_launch(description.c_str(), &error);
  if (error || !pipeline) {
    std::fprintf(stderr, "[video] cannot create sender: %s\n", error ? error->message : "unknown error");
    if (error) g_error_free(error);
    if (pipeline) gst_object_unref(pipeline);
    pipeline = nullptr;
    return false;
  }
  source = gst_bin_get_by_name(GST_BIN(pipeline), "frames");
  bus = gst_element_get_bus(pipeline);
  if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    std::fputs("[video] cannot start sender\n", stderr);
    video_sender_stop();
    return false;
  }
  frame_width = width;
  frame_height = height;
  std::fprintf(stderr, "[video] sending %dx%d at %d fps, %d kbit/s to %s:%u\n", width, height, fps,
               bitrate_kbps, host.c_str(), port);
  return true;
}

bool video_sender_submit(const unsigned char *bgra, size_t stride_bytes, int width, int height) {
  if (!pipeline) return false;
  check_for_errors();
  if (!pipeline) return false;
  const size_t row_bytes = static_cast<size_t>(width) * 4;
  if (!bgra || width != frame_width || height != frame_height || stride_bytes < row_bytes) return true;

  // copy out: the zed sdk reuses this buffer on the next retrieveImage
  GstBuffer *buffer = gst_buffer_new_allocate(nullptr, row_bytes * static_cast<size_t>(height), nullptr);
  if (!buffer) return true;
  GstMapInfo map{};
  if (!gst_buffer_map(buffer, &map, GST_MAP_WRITE)) {
    gst_buffer_unref(buffer);
    return true;
  }
  for (int y = 0; y < height; ++y)
    std::memcpy(map.data + static_cast<size_t>(y) * row_bytes, bgra + static_cast<size_t>(y) * stride_bytes,
                row_bytes);
  gst_buffer_unmap(buffer, &map);
  gst_app_src_push_buffer(GST_APP_SRC(source), buffer);
  return true;
}

void video_sender_stop() {
  if (pipeline) gst_element_set_state(pipeline, GST_STATE_NULL);
  if (source) gst_object_unref(source);
  if (bus) gst_object_unref(bus);
  if (pipeline) gst_object_unref(pipeline);
  pipeline = nullptr;
  source = nullptr;
  bus = nullptr;
  frame_width = frame_height = 0;
}
