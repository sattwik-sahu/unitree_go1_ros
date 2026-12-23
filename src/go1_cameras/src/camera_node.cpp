// Publishes the Go1's own cameras.
//
// For every camera in the `cameras` parameter it asks the agent on the robot's internal
// computer (internal/go1_camera_agent.py) for an H.264 stream, about once per second, and publishes each eye:
//   camera/<name>/<eye>/image_raw              sensor_msgs/Image (bgr8)
//   camera/<name>/<eye>/image_raw/compressed   sensor_msgs/CompressedImage (jpeg)
// The agent stops the stream when the requests stop, so the robot needs no clean-up.

#include <arpa/inet.h>
#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <gst/video/video.h>
#include <sys/socket.h>
#include <turbojpeg.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using sensor_msgs::msg::CompressedImage;
using sensor_msgs::msg::Image;
using Clock = std::chrono::steady_clock;

namespace
{

constexpr int kStallSeconds = 10;  // no picture for this long: ask for a fresh stream

struct Source
{
  const char * host;   // internal computer the camera is plugged into
  int port;            // UDP port the video arrives on (Unitree's numbering)
  const char * frame;  // optical frame in go1_description
};

const std::map<std::string, Source> kSources = {
  {"face", {"192.168.123.13", 9201, "camera_optical_face"}},
  {"chin", {"192.168.123.13", 9202, "camera_optical_chin"}},
  {"left", {"192.168.123.14", 9203, "camera_optical_left"}},
  {"right", {"192.168.123.14", 9204, "camera_optical_right"}},
  {"belly", {"192.168.123.15", 9205, "camera_optical_rearDown"}},
};

struct Eye
{
  bool left;
  rclcpp::Publisher<Image>::SharedPtr raw;
  rclcpp::Publisher<CompressedImage>::SharedPtr compressed;
};

struct Settings
{
  int width, height, fps, kbps, jpeg_quality;
  rclcpp::Duration latency{0, 0};
};

class Camera
{
public:
  Camera(
    rclcpp::Node & node, const std::string & name, const std::string & host, const Source & source,
    const std::vector<std::string> & eyes, const Settings & settings, int socket, int agent_port)
  : name_(name), host_(host), port_(source.port), frame_(source.frame), settings_(settings),
    socket_(socket), log_(node.get_logger()), clock_(node.get_clock()),
    // One JPEG encoder per camera: each camera runs in its own decoder thread
    jpeg_(tjInitCompress()), last_picture_(Clock::now().time_since_epoch().count())
  {
    agent_.sin_family = AF_INET;
    agent_.sin_port = htons(agent_port);
    if (inet_pton(AF_INET, host.c_str(), &agent_.sin_addr) != 1) {
      throw std::invalid_argument(name + ".host is not an IPv4 address: " + host);
    }
    for (const auto & eye : eyes) {
      const auto topic = "camera/" + name + "/" + eye + "/image_raw";
      const auto qos = rclcpp::QoS(1);  // newest picture only
      eyes_.push_back(
        {eye == "left", node.create_publisher<Image>(topic, qos),
          node.create_publisher<CompressedImage>(topic + "/compressed", qos)});
    }
    open();
  }

  ~Camera()
  {
    send("STOP " + name_ + " " + std::to_string(port_));
    close();
    tjDestroy(jpeg_);
  }

  Camera(const Camera &) = delete;
  Camera & operator=(const Camera &) = delete;

  const std::string & name() const {return name_;}

  /// Called once per second: keep the request alive and report problems.
  void tick()
  {
    if (auto * error = gst_bus_pop_filtered(bus_, GST_MESSAGE_ERROR)) {
      GError * reason = nullptr;
      gst_message_parse_error(error, &reason, nullptr);
      RCLCPP_WARN(log_, "%s: video decoder: %s; restarting it", name_.c_str(), reason->message);
      g_error_free(reason);
      gst_message_unref(error);
      close();
      open();
    }

    const auto now = Clock::now();
    const auto silent = now - Clock::time_point(Clock::duration(last_picture_.load()));
    const bool live = silent < std::chrono::seconds(2);
    if (live != live_) {
      live_ = live;
      if (live) {
        RCLCPP_INFO(log_, "%s: publishing", name_.c_str());
      } else {
        RCLCPP_WARN(log_, "%s: pictures stopped", name_.c_str());
      }
    }
    if (!live) {
      explain(now);
    }
    if (state_ == "streaming" && silent > std::chrono::seconds(kStallSeconds) &&
      now - last_restart_ > std::chrono::seconds(kStallSeconds))
    {
      last_restart_ = now;
      send("STOP " + name_ + " " + std::to_string(port_));
    }

    std::ostringstream request;
    request << "START " << name_ << ' ' << port_ << ' ' << settings_.width << ' '
            << settings_.height << ' ' << settings_.fps << ' ' << settings_.kbps;
    send(request.str());
  }

  void on_reply(const std::string & state, const std::string & text)
  {
    state_ = state;
    text_ = text;
    last_reply_ = Clock::now();
  }

private:
  void explain(Clock::time_point now)
  {
    if (now - last_report_ < std::chrono::seconds(5)) {
      return;
    }
    last_report_ = now;
    if (now - last_reply_ > std::chrono::seconds(4)) {
      RCLCPP_WARN(
        log_, "%s: no answer from the robot's internal computer %s. Is the robot on and connected by cable? "
        "First time: docker compose run --rm camera_setup", name_.c_str(), host_.c_str());
    } else if (state_ == "streaming") {
      RCLCPP_WARN(
        log_, "%s: the robot is sending, but no picture arrives. "
        "Does a firewall block UDP port %d?", name_.c_str(), port_);
    } else {
      RCLCPP_WARN(log_, "%s: %s: %s", name_.c_str(), state_.c_str(), text_.c_str());
    }
  }

  void send(const std::string & text) const
  {
    // Failure (cable out) shows up as "no answer"
    (void)!sendto(
      socket_, text.data(), text.size(), 0, reinterpret_cast<const sockaddr *>(&agent_),
      sizeof(agent_));
  }

  void open()
  {
    // No jitter buffer and single-threaded decoding: both would add delay
    const std::string description =
      "udpsrc port=" + std::to_string(port_) + " buffer-size=4194304 "
      "caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96\" ! "
      "rtph264depay ! h264parse ! avdec_h264 max-threads=1 output-corrupt=false ! "
      "queue max-size-buffers=1 leaky=downstream ! videoconvert ! video/x-raw,format=BGR ! "
      "appsink name=sink max-buffers=1 drop=true sync=false";
    GError * error = nullptr;
    pipeline_ = gst_parse_launch(description.c_str(), &error);
    if (error) {
      const std::string reason = error->message;
      g_error_free(error);
      throw std::runtime_error("GStreamer: " + reason);
    }
    GstAppSinkCallbacks callbacks{};
    callbacks.new_sample = [](GstAppSink * sink, gpointer self) {
        static_cast<Camera *>(self)->on_picture(sink);
        return GST_FLOW_OK;
      };
    auto * sink = gst_bin_get_by_name(GST_BIN(pipeline_), "sink");
    gst_app_sink_set_callbacks(GST_APP_SINK(sink), &callbacks, this, nullptr);
    gst_object_unref(sink);
    bus_ = gst_element_get_bus(pipeline_);
    gst_element_set_state(pipeline_, GST_STATE_PLAYING);
  }

  void close()
  {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
    gst_object_unref(bus_);
    gst_object_unref(pipeline_);
  }

  /// Runs in the decoder's thread.
  void on_picture(GstAppSink * sink)
  {
    std_msgs::msg::Header header;
    header.stamp = clock_->now() - settings_.latency;
    header.frame_id = frame_;

    GstSample * sample = gst_app_sink_pull_sample(sink);
    if (!sample) {
      return;
    }
    GstVideoInfo info;
    GstVideoFrame frame;
    if (gst_video_info_from_caps(&info, gst_sample_get_caps(sample)) &&
      gst_video_frame_map(&frame, &info, gst_sample_get_buffer(sample), GST_MAP_READ))
    {
      const auto * pixels = static_cast<const uint8_t *>(GST_VIDEO_FRAME_PLANE_DATA(&frame, 0));
      const int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&frame, 0);
      const int width = GST_VIDEO_FRAME_WIDTH(&frame) / 2;
      const int height = GST_VIDEO_FRAME_HEIGHT(&frame);
      for (const auto & eye : eyes_) {
        // The camera puts the LEFT eye in the right half of the picture
        publish(eye, header, pixels + (eye.left ? width * 3 : 0), stride, width, height);
      }
      last_picture_ = Clock::now().time_since_epoch().count();
      gst_video_frame_unmap(&frame);
    }
    gst_sample_unref(sample);
  }

  void publish(
    const Eye & eye, const std_msgs::msg::Header & header, const uint8_t * pixels, int stride,
    int width, int height)
  {
    if (eye.raw->get_subscription_count() > 0) {
      auto image = std::make_unique<Image>();
      image->header = header;
      image->width = width;
      image->height = height;
      image->encoding = "bgr8";
      image->step = width * 3;
      image->data.reserve(static_cast<size_t>(image->step) * height);
      for (int row = 0; row < height; ++row) {
        const auto * begin = pixels + static_cast<ptrdiff_t>(row) * stride;
        image->data.insert(image->data.end(), begin, begin + image->step);
      }
      eye.raw->publish(std::move(image));
    }
    if (eye.compressed->get_subscription_count() > 0) {
      unsigned char * jpeg = nullptr;
      unsigned long size = 0;  // NOLINT(runtime/int): the TurboJPEG API
      if (tjCompress2(
          jpeg_, pixels, width, stride, height, TJPF_BGR, &jpeg, &size, TJSAMP_420,
          settings_.jpeg_quality, TJFLAG_FASTDCT) == 0)
      {
        auto image = std::make_unique<CompressedImage>();
        image->header = header;
        image->format = "bgr8; jpeg compressed bgr8";
        image->data.assign(jpeg, jpeg + size);
        eye.compressed->publish(std::move(image));
      }
      tjFree(jpeg);
    }
  }

  const std::string name_, host_;
  const int port_;
  const std::string frame_;
  const Settings settings_;
  const int socket_;
  const rclcpp::Logger log_;
  const rclcpp::Clock::SharedPtr clock_;
  sockaddr_in agent_{};
  std::vector<Eye> eyes_;
  tjhandle jpeg_;
  GstElement * pipeline_ = nullptr;
  GstBus * bus_ = nullptr;

  std::atomic<Clock::rep> last_picture_;
  bool live_ = false;
  std::string state_ = "waiting", text_;
  Clock::time_point last_reply_ = Clock::now(), last_report_ = Clock::now(), last_restart_{};
};

class CameraNode : public rclcpp::Node
{
public:
  CameraNode()
  : Node("go1_cameras")
  {
    const auto names = declare_parameter("cameras", std::vector<std::string>{});
    const auto eyes = declare_parameter("eyes", std::vector<std::string>{"left"});
    const auto resolution = declare_parameter("resolution", "full");
    const auto agent_port = declare_parameter("agent_port", 9210);
    Settings settings{};
    settings.fps = declare_parameter("fps", 15);
    settings.kbps = declare_parameter("bitrate_kbps", 6000);
    settings.jpeg_quality = declare_parameter("jpeg_quality", 80);
    settings.latency = rclcpp::Duration::from_seconds(declare_parameter("latency", 0.0));

    if (resolution != "full" && resolution != "half") {
      throw std::invalid_argument("resolution must be full or half, not " + resolution);
    }
    settings.width = resolution == "full" ? 1856 : 928;
    settings.height = resolution == "full" ? 800 : 400;
    if (settings.fps < 1 || settings.fps > 30) {
      throw std::invalid_argument("fps must be 1 to 30");
    }
    if (settings.kbps < 100 || settings.kbps > 50000) {
      throw std::invalid_argument("bitrate_kbps must be 100 to 50000");
    }
    if (settings.jpeg_quality < 1 || settings.jpeg_quality > 100) {
      throw std::invalid_argument("jpeg_quality must be 1 to 100");
    }
    for (const auto & eye : eyes) {
      if (eye != "left" && eye != "right") {
        throw std::invalid_argument("eyes must be left and/or right, not " + eye);
      }
    }

    socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (socket_ < 0) {
      throw std::runtime_error("cannot open a UDP socket");
    }
    for (const auto & name : names) {
      const auto source = kSources.find(name);
      if (source == kSources.end()) {
        throw std::invalid_argument(
                "unknown camera '" + name + "'. Choose from: face, chin, left, right, belly");
      }
      const auto host = declare_parameter(name + ".host", source->second.host);
      cameras_.push_back(
        std::make_unique<Camera>(
          *this, name, host, source->second, eyes, settings, socket_, agent_port));
      cameras_.back()->tick();
    }
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {tick();});
  }

  ~CameraNode() override
  {
    cameras_.clear();  // tells the robot to stop, so before the socket closes
    if (socket_ >= 0) {
      ::close(socket_);
    }
  }

private:
  void tick()
  {
    char buffer[512];
    ssize_t size;
    while ((size = recv(socket_, buffer, sizeof(buffer), 0)) > 0) {
      std::istringstream reply(std::string(buffer, size));
      std::string name, state, text;
      reply >> name >> state;
      std::getline(reply >> std::ws, text);
      for (auto & camera : cameras_) {
        if (camera->name() == name) {
          camera->on_reply(state, text);
        }
      }
    }
    for (auto & camera : cameras_) {
      camera->tick();
    }
  }

  int socket_ = -1;
  std::vector<std::unique_ptr<Camera>> cameras_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  gst_init(nullptr, nullptr);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<CameraNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("go1_cameras"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
