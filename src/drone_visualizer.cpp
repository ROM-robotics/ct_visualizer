// Interactive ROS2 drone camera visualizer.
//
// On startup, this node shows a small Qt dialog with two drop-down lists that
// list every sensor_msgs/msg/Image topic currently visible on the ROS2 graph,
// so the user can pick a "front" and a "back" camera topic (e.g.
// /uav_1/camera/front/image and /uav_1/camera/back/image, bridged from
// px4-autopilot through micro-XRCE-DDS). Pressing OK closes the dialog and the
// node continues: it subscribes to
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
#include <px4_msgs/msg/telemetry_status.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QVBoxLayout>

using sensor_msgs::msg::Image;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::SensorGps;
using px4_msgs::msg::BatteryStatus;
using px4_msgs::msg::TelemetryStatus;

namespace
{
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
  int satellites = 0;

  bool have_battery = false;
  double battery_voltage_v = 0.0;
  double battery_remaining_pct = 0.0;
  double battery_current_a = -1.0;   // negative = invalid in PX4
  double battery_used_mah = -1.0;    // negative = invalid in PX4

  bool have_link = false;
  double rx_rate_kbps = 0.0;   // received bytes/s average, in kB/s
  double msg_loss_pct = 0.0;   // received MAVLink message loss rate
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
    if (!selectCameraTopicsViaUi(front_topic_, back_topic_, quest_vr_requested)) {
      RCLCPP_WARN(get_logger(), "Topic selection cancelled; shutting down.");
      rclcpp::shutdown();
      return;
    }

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
        px4_namespace_ + "/fmu/out/battery_status_v1", telemetry_qos,
        std::bind(&DroneVisualizer::batteryCallback, this, std::placeholders::_1), telemetry_opts);

      telemetry_status_sub_ = this->create_subscription<TelemetryStatus>(
        px4_namespace_ + "/fmu/out/telemetry_status", telemetry_qos,
        std::bind(&DroneVisualizer::telemetryStatusCallback, this, std::placeholders::_1), telemetry_opts);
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

  // Shows a small Qt dialog with two drop-down lists (front / back image topics),
  // a USE_QUEST_VR checkbox (unchecked by default) and an OK button. Blocks until
  // the dialog is closed; returns false if the user cancelled / closed it.
  bool selectCameraTopicsViaUi(std::string & front_topic, std::string & back_topic, bool & use_quest_vr)
  {
    std::vector<std::string> topics = discoverImageTopicsWithRetry();

    int qt_argc = 1;
    char qt_arg0[] = "ct_visualizer_drone_visualizer";
    char * qt_argv[] = {qt_arg0, nullptr};
    QApplication app(qt_argc, qt_argv);

    QDialog dialog;
    dialog.setWindowTitle("Drone Visualizer - Select Camera Topics");
    dialog.setMinimumWidth(520);

    auto * front_combo = new QComboBox;
    auto * back_combo = new QComboBox;
    auto * quest_check = new QCheckBox("USE_QUEST_VR");
    quest_check->setChecked(false);
    auto * refresh_button = new QPushButton("Refresh topic list");
    auto * ok_button = new QPushButton("OK");
    auto * cancel_button = new QPushButton("Cancel");

    // Only an explicit click on OK may confirm: with no default button, a stray Enter
    // key press (e.g. the one that launched the node) cannot skip the dialog.
    // (QDialogButtonBox is avoided because it forces the OK button to be the default.)
    for (auto * button : {refresh_button, ok_button, cancel_button}) {
      button->setAutoDefault(false);
      button->setDefault(false);
    }

    auto * form = new QFormLayout;
    form->addRow("Front camera topic:", front_combo);
    form->addRow("Back camera topic:", back_combo);
    auto * layout = new QVBoxLayout(&dialog);
    layout->addLayout(form);
    layout->addWidget(quest_check);
    layout->addWidget(refresh_button);
    auto * button_row = new QHBoxLayout;
    button_row->addStretch();
    button_row->addWidget(ok_button);
    button_row->addWidget(cancel_button);
    layout->addLayout(button_row);

    // Fills both combos from `topics`, preselecting the previous choice when it is
    // still available, otherwise the first topic whose name contains front/back.
    auto populate = [&](const QString & prev_front, const QString & prev_back) {
      front_combo->clear();
      back_combo->clear();
      int front_idx = 0;
      int back_idx = std::min<int>(1, static_cast<int>(topics.size()) - 1);
      for (size_t i = 0; i < topics.size(); ++i) {
        const QString name = QString::fromStdString(topics[i]);
        front_combo->addItem(name);
        back_combo->addItem(name);
        const int idx = static_cast<int>(i);
        if (prev_front.isEmpty() && containsIgnoreCase(topics[i], "front")) front_idx = idx;
        if (prev_back.isEmpty() && containsIgnoreCase(topics[i], "back")) back_idx = idx;
        if (name == prev_front) front_idx = idx;
        if (name == prev_back) back_idx = idx;
      }
      front_combo->setCurrentIndex(front_idx);
      back_combo->setCurrentIndex(std::max(0, back_idx));
    };
    populate("", "");

    QObject::connect(refresh_button, &QPushButton::clicked, [&]() {
      const QString prev_front = front_combo->currentText();
      const QString prev_back = back_combo->currentText();
      topics = discoverImageTopicsWithRetry();
      populate(prev_front, prev_back);
    });
    QObject::connect(ok_button, &QPushButton::clicked, &dialog, &QDialog::accept);
    QObject::connect(cancel_button, &QPushButton::clicked, &dialog, &QDialog::reject);

    // Lets Ctrl-C / SIGTERM close the dialog; rclcpp's signal handler alone cannot stop Qt's event loop.
    QTimer shutdown_poll;
    QObject::connect(&shutdown_poll, &QTimer::timeout, [&]() {
      if (!rclcpp::ok()) dialog.reject();
    });
    shutdown_poll.start(200);

    if (dialog.exec() != QDialog::Accepted) {
      return false;
    }

    front_topic = front_combo->currentText().toStdString();
    back_topic = back_combo->currentText().toStdString();
    use_quest_vr = quest_check->isChecked();
    return true;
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
    telemetry_.satellites = msg->satellites_used;
    telemetry_.have_gps = true;
  }

  void batteryCallback(const BatteryStatus::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.battery_voltage_v = msg->voltage_v;
    telemetry_.battery_remaining_pct = msg->remaining * 100.0;
    telemetry_.battery_current_a = msg->current_a;
    telemetry_.battery_used_mah = msg->discharged_mah;
    telemetry_.have_battery = true;
  }

  void telemetryStatusCallback(const TelemetryStatus::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    telemetry_.rx_rate_kbps = msg->rx_rate_avg / 1000.0;
    telemetry_.msg_loss_pct = msg->rx_message_lost_rate * 100.0;
    telemetry_.have_link = true;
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

    drawOsdText(canvas, (front_is_active ? "FRONT" : "BACK") + std::string(" [ACTIVE]  ") + active_topic,
      {canvas.cols / 2 - 230, 30}, 0.6);

    drawOsdOverlay(canvas);
    return canvas;
  }

  // White OSD text with a dark outline so it stays readable on any video background.
  static void drawOsdText(cv::Mat & canvas, const std::string & text, cv::Point org, double scale)
  {
    cv::putText(canvas, text, org, cv::FONT_HERSHEY_DUPLEX, scale, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(canvas, text, org, cv::FONT_HERSHEY_DUPLEX, scale, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  }

  static void drawOsdLine(cv::Mat & canvas, cv::Point a, cv::Point b, int thickness = 2)
  {
    cv::line(canvas, a, b, cv::Scalar(0, 0, 0), thickness + 2, cv::LINE_AA);
    cv::line(canvas, a, b, cv::Scalar(255, 255, 255), thickness, cv::LINE_AA);
  }

  static void drawSatelliteIcon(cv::Mat & canvas, cv::Point c)
  {
    drawOsdLine(canvas, {c.x - 16, c.y + 8}, {c.x - 4, c.y - 4});  // left solar panel
    drawOsdLine(canvas, {c.x + 4, c.y + 4}, {c.x + 16, c.y - 8});  // right solar panel
    drawOsdLine(canvas, {c.x - 6, c.y + 6}, {c.x + 6, c.y - 6}, 6);  // body
    drawOsdLine(canvas, {c.x, c.y + 10}, {c.x + 8, c.y + 14}, 1);   // antenna
  }

  static void drawGaugeIcon(cv::Mat & canvas, cv::Point c)
  {
    cv::ellipse(canvas, c, {18, 18}, 0, 180, 360, cv::Scalar(0, 0, 0), 5, cv::LINE_AA);
    cv::ellipse(canvas, c, {18, 18}, 0, 180, 360, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    drawOsdLine(canvas, c, {c.x + 10, c.y - 12}, 2);
  }

  // Draws the FPV OSD telemetry overlay on the active view, laid out like a real
  // FPV goggle OSD (see src/example/basic.png and detail.png):
  //   top-left    satellites          top-right  link quality (RSSI)
  //   centre      speed + gauge icon
  //   bottom row  battery V | craft name | consumed mAh | current A
  //   above that  LAT/LON (left)  |  HOME dist, heading, ALT (right)
  // The right edge is kept clear of the picture-in-picture inset.
  void drawOsdOverlay(cv::Mat & canvas)
  {
    TelemetrySnapshot t;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      t = telemetry_;
    }

    const std::string na = "--";
    const auto fixed = [&](bool have, double v, int prec) { return have ? formatFixed(v, prec) : na; };
    const int w = canvas.cols;
    const int h = canvas.rows;
    const double big = 0.9;

    // Top-left: satellite count.
    drawSatelliteIcon(canvas, {45, 110});
    drawOsdText(canvas, t.have_gps ? std::to_string(t.satellites) : na, {85, 120}, big);

    // Top-right: radio link quality.
    drawOsdText(canvas, "RX   " + fixed(t.have_link, t.rx_rate_kbps, 1) + " kB/s", {w - 280, 110}, big);
    drawOsdText(canvas, "LOSS " + fixed(t.have_link, t.msg_loss_pct, 1) + " %", {w - 280, 145}, big);

    // Centre: ground speed with gauge icon.
    drawGaugeIcon(canvas, {w / 2 - 110, h / 2 + 90});
    drawOsdText(canvas, fixed(t.have_local_position, t.speed_kmh, 0) + " km/h", {w / 2 - 70, h / 2 + 100}, 1.2);

    // Second row from the bottom: position, home distance / heading, altitude.
    const int row2 = h - 75;
    drawOsdText(canvas, "LAT " + fixed(t.have_gps, t.latitude_deg, 7), {30, row2 - 35}, big);
    drawOsdText(canvas, "LON " + fixed(t.have_gps, t.longitude_deg, 7), {30, row2}, big);
    drawOsdText(canvas, "HOME " + fixed(t.have_local_position, t.home_distance_m, 0) + "m   HDG " +
      fixed(t.have_local_position, t.heading_deg, 0), {480, row2 - 35}, big);
    drawOsdText(canvas, "ALT " + fixed(t.have_local_position, t.altitude_m, 1) + " m", {690, row2}, big);

    // Bottom row: battery, craft name, consumption, current.
    const int row1 = h - 25;
    drawOsdText(canvas, fixed(t.have_battery, t.battery_voltage_v, 2) + "V", {30, row1}, big);
    drawOsdText(canvas, fixed(t.have_battery, t.battery_remaining_pct, 0) + "%", {190, row1}, big);
    drawOsdText(canvas, craft_name_, {330, row1}, big);
    drawOsdText(canvas, (t.have_battery && t.battery_used_mah >= 0 ? formatFixed(t.battery_used_mah, 0) : na) + "mAh",
      {560, row1}, big);
    drawOsdText(canvas, (t.have_battery && t.battery_current_a >= 0 ? formatFixed(t.battery_current_a, 1) : na) + "A",
      {790, row1}, big);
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
  rclcpp::Subscription<TelemetryStatus>::SharedPtr telemetry_status_sub_;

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
