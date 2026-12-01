// Interactive ROS2 drone camera visualizer.
//
// On startup, this node shows an OpenCV "dropdown" selection UI (trackbars)
// that lists every sensor_msgs/msg/Image topic currently visible on the ROS2
// graph, so the user can pick a "front" and a "back" camera topic (e.g.
// /uav_1/camera/front/image and /uav_1/camera/back/image, bridged from
// px4-autopilot through micro-XRCE-DDS). Once confirmed, it subscribes to
// both image topics plus the matching uav_x PX4 telemetry topics, and shows
// a single combined window: the "active" view (front by default) is shown
// large, the other view is shown small as a picture-in-picture inset.
// Clicking the small inset swaps which view is active/large. The active
// view carries an FPV OSD telemetry overlay, categorised the same way as
// fpv_drone_osd_telemetry_categorization.md (speed, GPS, altitude/heading,
// battery, signal).
//
// A rclcpp::executors::MultiThreadedExecutor spins the subscriptions on a
// background thread so image/telemetry callbacks never block (or get
// blocked by) the GUI loop running on the main thread.
//
// Build with -DUSE_QUEST_VR to compile the (stub) Meta Quest / OpenXR
// render path instead of the OpenCV highgui window.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/sensor_gps.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/radio_status.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

using sensor_msgs::msg::Image;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::SensorGps;
using px4_msgs::msg::BatteryStatus;
using px4_msgs::msg::RadioStatus;

namespace
{
constexpr const char * kSelectWindow = "Drone Visualizer - Select Camera Topics";
constexpr const char * kMainWindow = "Drone Visualizer";
constexpr const char * kDefaultFrontTopic = "/uav_1/camera/front/image";
constexpr const char * kDefaultBackTopic = "/uav_1/camera/back/image";

bool containsIgnoreCase(const std::string & haystack, const std::string & needle)
{
  auto it = std::search(
    haystack.begin(), haystack.end(), needle.begin(), needle.end(),
    [](unsigned char a, unsigned char b) { return std::tolower(a) == std::tolower(b); });
  return it != haystack.end();
}

std::string formatFixed(double value, int precision)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << value;
  return oss.str();
}
}  // namespace

// Latest telemetry values pulled from the PX4 topics matching the selected
// uav_x namespace, mirroring the categories in fpv_drone_osd_telemetry_categorization.md.
struct TelemetrySnapshot
{
  bool have_local_position = false;
  double altitude_m = 0.0;
  double speed_kmh = 0.0;
  double home_distance_m = 0.0;
  double heading_deg = 0.0;

  bool have_gps = false;
  double latitude_deg = 0.0;
  double longitude_deg = 0.0;

  bool have_battery = false;
  double battery_voltage_v = 0.0;
  double battery_remaining_pct = 0.0;

  bool have_radio = false;
  int rssi = 0;
  int remote_rssi = 0;
};

class DroneVisualizer : public rclcpp::Node
{
public:
  DroneVisualizer()
  : Node("ct_visualizer_drone_visualizer")
  {
    this->declare_parameter<std::string>("craft_name", "UAV-1");
    craft_name_ = this->get_parameter("craft_name").as_string();

    bool quest_vr_requested = false;
    selectCameraTopicsViaUi(front_topic_, back_topic_, quest_vr_requested);

#ifndef USE_QUEST_VR
    if (quest_vr_requested) {
      RCLCPP_WARN(get_logger(),
        "USE_QUEST_VR was checked in the selection UI, but this binary was built "
        "without -DUSE_QUEST_VR. Falling back to the OpenCV display window.");
    }
#else
    (void)quest_vr_requested;
#endif

    px4_namespace_ = deriveNamespace(front_topic_);
    RCLCPP_INFO(get_logger(), "Front camera topic: %s", front_topic_.c_str());
    RCLCPP_INFO(get_logger(), "Back camera topic:  %s", back_topic_.c_str());
    RCLCPP_INFO(get_logger(), "PX4 telemetry namespace: %s",
      px4_namespace_.empty() ? "(none found, OSD will show N/A)" : px4_namespace_.c_str());

    image_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    telemetry_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions image_opts;
    image_opts.callback_group = image_callback_group_;
    rclcpp::SubscriptionOptions telemetry_opts;
    telemetry_opts.callback_group = telemetry_callback_group_;

    const auto image_qos = rclcpp::SensorDataQoS().keep_last(5);

    front_sub_ = this->create_subscription<Image>(
      front_topic_, image_qos,
      [this](const Image::ConstSharedPtr msg) { imageCallback(msg, true); }, image_opts);

    back_sub_ = this->create_subscription<Image>(
      back_topic_, image_qos,
      [this](const Image::ConstSharedPtr msg) { imageCallback(msg, false); }, image_opts);

    if (!px4_namespace_.empty()) {
      rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
      const auto telemetry_qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

      local_position_sub_ = this->create_subscription<VehicleLocalPosition>(
        px4_namespace_ + "/fmu/out/vehicle_local_position_v1", telemetry_qos,
        std::bind(&DroneVisualizer::localPositionCallback, this, std::placeholders::_1),
        telemetry_opts);

      gps_sub_ = this->create_subscription<SensorGps>(
        px4_namespace_ + "/fmu/out/vehicle_gps_position", telemetry_qos,
        std::bind(&DroneVisualizer::gpsCallback, this, std::placeholders::_1), telemetry_opts);

      battery_sub_ = this->create_subscription<BatteryStatus>(
        px4_namespace_ + "/fmu/out/battery_status", telemetry_qos,
        std::bind(&DroneVisualizer::batteryCallback, this, std::placeholders::_1), telemetry_opts);

      radio_sub_ = this->create_subscription<RadioStatus>(
        px4_namespace_ + "/fmu/out/radio_status", telemetry_qos,
        std::bind(&DroneVisualizer::radioCallback, this, std::placeholders::_1), telemetry_opts);
    }
  }

  // Blocking display loop. Call this from main() after the node has been
  // added to a spinning executor. Returns once the user quits (ESC/'q',
  // closing the window, or rclcpp shutdown).
  void run()
  {
#ifdef USE_QUEST_VR
    renderQuestVrLoop();
#else
    renderCvWindowLoop();
#endif
  }

  void requestStop() { stop_requested_.store(true); }

private:
  // ---- Topic discovery & selection UI -------------------------------------------------

  std::vector<std::string> discoverImageTopics() const
  {
    std::vector<std::string> topics;
    for (const auto & [name, types] : this->get_topic_names_and_types()) {
      if (std::find(types.begin(), types.end(), std::string("sensor_msgs/msg/Image")) != types.end()) {
        topics.push_back(name);
      }
    }
    std::sort(topics.begin(), topics.end());
    return topics;
  }

  std::vector<std::string> discoverImageTopicsWithRetry() const
  {
    std::vector<std::string> topics;
    for (int attempt = 0; attempt < 10 && topics.empty(); ++attempt) {
      topics = discoverImageTopics();
      if (!topics.empty()) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    if (topics.empty()) {
      RCLCPP_WARN(get_logger(),
        "No sensor_msgs/msg/Image topics discovered on the ROS2 graph yet; "
        "offering the default uav_1 camera topics (they will connect once published).");
      topics = {kDefaultFrontTopic, kDefaultBackTopic};
    }
    return topics;
  }

  // uav_x / drone_x / px4_x namespace that the chosen front camera topic lives under,
  // used to subscribe to the matching PX4 telemetry topics for the OSD overlay.
  static std::string deriveNamespace(const std::string & topic)
  {
    static const std::regex ns_pattern(R"(/(uav_\d+|drone\d+|px4_\d+))", std::regex::icase);
    std::smatch match;
    if (std::regex_search(topic, match, ns_pattern)) {
      return match.str(0);
    }
    return "";
  }

  void selectCameraTopicsViaUi(std::string & front_topic, std::string & back_topic, bool & use_quest_vr)
  {
    std::vector<std::string> topics = discoverImageTopicsWithRetry();
    const int max_idx = std::max(0, static_cast<int>(topics.size()) - 1);

    int front_idx = 0;
    int back_idx = std::min(1, max_idx);
    for (size_t i = 0; i < topics.size(); ++i) {
      if (containsIgnoreCase(topics[i], "front")) front_idx = static_cast<int>(i);
      if (containsIgnoreCase(topics[i], "back")) back_idx = static_cast<int>(i);
    }

    int quest_vr_flag = 0;  // default unchecked, as required

    cv::namedWindow(kSelectWindow, cv::WINDOW_NORMAL);
    cv::resizeWindow(kSelectWindow, 820, 520);
    cv::createTrackbar("Front Topic", kSelectWindow, &front_idx, max_idx);
    cv::createTrackbar("Back Topic", kSelectWindow, &back_idx, max_idx);
    cv::createTrackbar("USE_QUEST_VR 0=off 1=on", kSelectWindow, &quest_vr_flag, 1);
    cv::setTrackbarPos("USE_QUEST_VR 0=off 1=on", kSelectWindow, 0);

    bool confirmed = false;
    bool window_seen_visible = false;  // guards against a false "closed" read before the WM maps the window
    while (rclcpp::ok() && !confirmed) {
      cv::Mat canvas(520, 820, CV_8UC3, cv::Scalar(25, 25, 25));
      cv::putText(canvas, "Select the FRONT / BACK camera topics to subscribe to", {20, 30},
        cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255, 255, 255), 2);
      cv::putText(canvas,
        "Use the trackbars above. ENTER/S = confirm, R = refresh topic list, ESC = use current selection",
        {20, 55}, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 200, 200), 1);

      int y = 95;
      for (size_t i = 0; i < topics.size() && y <= 480; ++i, y += 24) {
        cv::Scalar color(180, 180, 180);
        std::string tag;
        if (static_cast<int>(i) == front_idx && static_cast<int>(i) == back_idx) {
          color = cv::Scalar(0, 165, 255);
          tag = "  [FRONT + BACK]";
        } else if (static_cast<int>(i) == front_idx) {
          color = cv::Scalar(0, 220, 0);
          tag = "  [FRONT]";
        } else if (static_cast<int>(i) == back_idx) {
          color = cv::Scalar(0, 220, 255);
          tag = "  [BACK]";
        }
        cv::putText(canvas, std::to_string(i) + ": " + topics[i] + tag, {20, y},
          cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
      }

      cv::imshow(kSelectWindow, canvas);
      const int key = cv::waitKey(30);
      if (key == 13 || key == 's' || key == 'S') {
        confirmed = true;
      } else if (key == 'r' || key == 'R') {
        topics = discoverImageTopicsWithRetry();
        const int new_max = std::max(0, static_cast<int>(topics.size()) - 1);
        cv::setTrackbarMax("Front Topic", kSelectWindow, new_max);
        cv::setTrackbarMax("Back Topic", kSelectWindow, new_max);
        front_idx = std::min(front_idx, new_max);
        back_idx = std::min(back_idx, new_max);
      } else if (key == 27) {
        confirmed = true;  // use whatever is currently highlighted
      }
      const double visible = cv::getWindowProperty(kSelectWindow, cv::WND_PROP_VISIBLE);
      if (visible >= 1) {
        window_seen_visible = true;
      } else if (window_seen_visible) {
        confirmed = true;  // user actually closed the window (e.g. via the X button)
      }
    }

    const int clamped_front = std::clamp(front_idx, 0, max_idx);
    const int clamped_back = std::clamp(back_idx, 0, max_idx);
    front_topic = topics.empty() ? kDefaultFrontTopic : topics[static_cast<size_t>(clamped_front)];
    back_topic = topics.empty() ? kDefaultBackTopic : topics[static_cast<size_t>(clamped_back)];
    use_quest_vr = cv::getTrackbarPos("USE_QUEST_VR 0=off 1=on", kSelectWindow) != 0;

    cv::destroyWindow(kSelectWindow);
  }

  // ---- Subscription callbacks ----------------------------------------------------------

  void imageCallback(const Image::ConstSharedPtr & msg, bool is_front)
  {
    cv::Mat frame;
    try {
      frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge conversion failed for %s image: %s",
        is_front ? "front" : "back", e.what());
      return;
    }
    std::lock_guard<std::mutex> lock(image_mutex_);
    (is_front ? front_image_ : back_image_) = std::move(frame);
  }

  void localPositionCallback(const VehicleLocalPosition::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.altitude_m = -msg->z;
    telemetry_.speed_kmh = std::sqrt(
      msg->vx * msg->vx + msg->vy * msg->vy + msg->vz * msg->vz) * 3.6;
    telemetry_.home_distance_m = std::sqrt(msg->x * msg->x + msg->y * msg->y);
    telemetry_.heading_deg = msg->heading * 180.0 / M_PI;
    telemetry_.have_local_position = true;
  }

  void gpsCallback(const SensorGps::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.latitude_deg = msg->latitude_deg;
    telemetry_.longitude_deg = msg->longitude_deg;
    telemetry_.have_gps = true;
  }

  void batteryCallback(const BatteryStatus::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.battery_voltage_v = msg->voltage_v;
    telemetry_.battery_remaining_pct = msg->remaining * 100.0;
    telemetry_.have_battery = true;
  }

  void radioCallback(const RadioStatus::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.rssi = msg->rssi;
    telemetry_.remote_rssi = msg->remote_rssi;
    telemetry_.have_radio = true;
  }

  // ---- Display ---------------------------------------------------------------------------

#ifdef USE_QUEST_VR
  // Sample stub only: wire up the real Meta Quest / OpenXR stereo rendering
  // pipeline here (swapchain creation, pose tracking, frame submission).
  void renderQuestVrLoop()
  {
    RCLCPP_WARN(get_logger(),
      "USE_QUEST_VR build: Quest VR rendering is not implemented. This is a placeholder "
      "loop; replace it with your OpenXR/Quest compositor integration.");
    rclcpp::Rate rate(10.0);
    while (rclcpp::ok() && !stop_requested_.load()) {
      // In a real implementation: pull the latest composed frame (see
      // composeFrame()) and submit it to the Quest VR swapchain instead of
      // displaying it with cv::imshow.
      rate.sleep();
    }
  }
#else
  void renderCvWindowLoop()
  {
    cv::namedWindow(kMainWindow, cv::WINDOW_NORMAL);
    cv::setMouseCallback(kMainWindow, &DroneVisualizer::mouseCallbackThunk, this);

    bool window_seen_visible = false;  // guards against a false "closed" read before the WM maps the window
    while (rclcpp::ok() && !stop_requested_.load()) {
      cv::Mat frame = composeFrame();
      cv::imshow(kMainWindow, frame);

      const int key = cv::waitKey(33);
      if (key == 27 || key == 'q' || key == 'Q') {
        break;
      }
      const double visible = cv::getWindowProperty(kMainWindow, cv::WND_PROP_VISIBLE);
      if (visible >= 1) {
        window_seen_visible = true;
      } else if (window_seen_visible) {
        break;  // user actually closed the window (e.g. via the X button)
      }
    }
    cv::destroyWindow(kMainWindow);
  }
#endif

  cv::Mat composeFrame()
  {
    cv::Mat front, back;
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      front = front_image_.clone();
      back = back_image_.clone();
    }

    const bool front_is_active = front_active_.load();
    const cv::Mat & active_src = front_is_active ? front : back;
    const cv::Mat & inset_src = front_is_active ? back : front;
    const std::string & active_topic = front_is_active ? front_topic_ : back_topic_;
    const std::string & inset_label = front_is_active ? "BACK" : "FRONT";

    const cv::Size active_size(1280, 720);
    const cv::Size inset_size(320, 180);

    cv::Mat canvas(active_size, CV_8UC3, cv::Scalar(30, 30, 30));
    if (!active_src.empty()) {
      cv::resize(active_src, canvas, active_size);
    } else {
      cv::putText(canvas, "Waiting for " + active_topic + " ...", {40, active_size.height / 2},
        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
    }

    const int margin = 20;
    const cv::Rect inset_rect(
      active_size.width - inset_size.width - margin,
      active_size.height - inset_size.height - margin,
      inset_size.width, inset_size.height);

    cv::Mat inset_view(inset_size, CV_8UC3, cv::Scalar(0, 0, 0));
    if (!inset_src.empty()) {
      cv::resize(inset_src, inset_view, inset_size);
    } else {
      cv::putText(inset_view, "No Signal", {60, inset_size.height / 2},
        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 0, 255), 2);
    }
    inset_view.copyTo(canvas(inset_rect));
    cv::rectangle(canvas, inset_rect, cv::Scalar(255, 255, 255), 2);
    cv::putText(canvas, inset_label + " (click to swap)", {inset_rect.x, inset_rect.y - 8},
      cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

    {
      std::lock_guard<std::mutex> lock(view_rect_mutex_);
      inset_view_rect_ = inset_rect;
    }

    cv::putText(canvas, (front_is_active ? "FRONT" : "BACK") + std::string(" [ACTIVE]"),
      {20, canvas.rows - 20}, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

    drawOsdOverlay(canvas, active_topic);
    return canvas;
  }

  // Draws the FPV OSD telemetry overlay on the active view, following the
  // same categories as fpv_drone_osd_telemetry_categorization.md: speed,
  // GPS location, altitude/distance/navigation, battery, and signal quality.
  void drawOsdOverlay(cv::Mat & canvas, const std::string & active_topic)
  {
    TelemetrySnapshot t;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      t = telemetry_;
    }

    std::vector<std::string> lines;
    lines.push_back("CRAFT: " + craft_name_ + "   SRC: " + active_topic);
    lines.push_back("SPEED: " + (t.have_local_position ? formatFixed(t.speed_kmh, 1) : "N/A") + " km/h");
    lines.push_back(
      "ALT: " + (t.have_local_position ? formatFixed(t.altitude_m, 1) : "N/A") + " m" +
      "   HOME DIST: " + (t.have_local_position ? formatFixed(t.home_distance_m, 1) : "N/A") + " m" +
      "   HDG: " + (t.have_local_position ? formatFixed(t.heading_deg, 0) : "N/A") + " deg");
    lines.push_back(
      "LAT: " + (t.have_gps ? formatFixed(t.latitude_deg, 7) : "N/A") +
      "   LON: " + (t.have_gps ? formatFixed(t.longitude_deg, 7) : "N/A"));
    lines.push_back(
      "BATTERY: " + (t.have_battery ? formatFixed(t.battery_voltage_v, 2) : "N/A") + " V" +
      "   " + (t.have_battery ? formatFixed(t.battery_remaining_pct, 0) : "N/A") + " %");
    lines.push_back(
      "SIGNAL (RSSI): " + (t.have_radio ? std::to_string(t.rssi) : "N/A") +
      "   REMOTE: " + (t.have_radio ? std::to_string(t.remote_rssi) : "N/A"));

    const int box_w = 460;
    const int line_h = 24;
    const int box_h = static_cast<int>(lines.size()) * line_h + 20;
    cv::Rect box(20, 50, box_w, box_h);
    box &= cv::Rect(0, 0, canvas.cols, canvas.rows);

    cv::Mat overlay = canvas.clone();
    cv::rectangle(overlay, box, cv::Scalar(0, 0, 0), cv::FILLED);
    cv::addWeighted(overlay, 0.55, canvas, 0.45, 0, canvas);
    cv::rectangle(canvas, box, cv::Scalar(0, 200, 0), 1);

    int y = box.y + 22;
    for (const auto & line : lines) {
      cv::putText(canvas, line, {box.x + 12, y}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
        cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
      y += line_h;
    }
  }

  static void mouseCallbackThunk(int event, int x, int y, int /*flags*/, void * userdata)
  {
    auto * self = static_cast<DroneVisualizer *>(userdata);
    if (self) self->handleMouseClick(event, x, y);
  }

  void handleMouseClick(int event, int x, int y)
  {
    if (event != cv::EVENT_LBUTTONDOWN) return;
    bool inside;
    {
      std::lock_guard<std::mutex> lock(view_rect_mutex_);
      inside = inset_view_rect_.contains(cv::Point(x, y));
    }
    if (inside) {
      const bool was_front_active = front_active_.load();
      front_active_.store(!was_front_active);
      RCLCPP_INFO(get_logger(), "Active view swapped -> %s", was_front_active ? "BACK" : "FRONT");
    }
  }

  // ---- Members ------------------------------------------------------------------------

  std::string craft_name_;
  std::string front_topic_;
  std::string back_topic_;
  std::string px4_namespace_;

  rclcpp::CallbackGroup::SharedPtr image_callback_group_;
  rclcpp::CallbackGroup::SharedPtr telemetry_callback_group_;

  rclcpp::Subscription<Image>::SharedPtr front_sub_;
  rclcpp::Subscription<Image>::SharedPtr back_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<SensorGps>::SharedPtr gps_sub_;
  rclcpp::Subscription<BatteryStatus>::SharedPtr battery_sub_;
  rclcpp::Subscription<RadioStatus>::SharedPtr radio_sub_;

  std::mutex image_mutex_;
  cv::Mat front_image_;
  cv::Mat back_image_;

  std::mutex telemetry_mutex_;
  TelemetrySnapshot telemetry_;

  std::mutex view_rect_mutex_;
  cv::Rect inset_view_rect_;

  std::atomic<bool> front_active_{true};   // front view is active by default
  std::atomic<bool> stop_requested_{false};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DroneVisualizer>();

  // Multi-threaded executor so image/telemetry callbacks are processed
  // concurrently and never lag behind the GUI loop on the main thread.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  std::thread spin_thread([&executor]() { executor.spin(); });

  node->run();

  node->requestStop();
  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  rclcpp::shutdown();
  return 0;
}
