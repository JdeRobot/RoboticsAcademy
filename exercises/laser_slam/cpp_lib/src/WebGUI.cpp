#include "WebGUI.hpp"
#include "common_interfaces_cpp/hal/odometry.hpp"
#include "common_interfaces_cpp/webgui/RTFMonitor.hpp"
#include "common_interfaces_cpp/webgui/WebGUIBridge.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <atomic>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <mutex>
#include <optional>
#include <stdexcept>

// The map image is 590 x 590 pixels of 5 cm, the world origin is at its centre
static constexpr int MAP_WIDTH = 590;
static constexpr int MAP_HEIGHT = 590;
static constexpr double SCALE = 20.0;
static constexpr double OFFSET_X = 295.0;
static constexpr double OFFSET_Y = 295.0;

static double quat_to_yaw(const geometry_msgs::msg::Quaternion &q) {
  double rotate_za0 = 2.0 * (q.x * q.y + q.w * q.z);
  double rotate_za1 = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
  if (rotate_za0 != 0.0 && rotate_za1 != 0.0)
    return std::atan2(rotate_za0, rotate_za1);
  return 0.0;
}

static std::string pose_string(double a, double b, double c) {
  return "(" + std::to_string(a) + ", " + std::to_string(b) + ", " +
         std::to_string(c) + ")";
}

class WebGUINode : public BaseWebGUI {
public:
  WebGUINode()
      : BaseWebGUI("webgui_node", "127.0.0.1", "2303", 30.0),
        image_updated_(false),
        last_image_payload_("{\"user_map\":null,\"shape\":0}"),
        gui_iterations_(0),
        rtf_monitor_("/stats", std::chrono::milliseconds(500)) {
    odom_node_ = std::make_shared<OdometryNode>("/do150/odom", "webgui_odom");
    aux_node_ = std::make_shared<rclcpp::Node>("webgui_aux");

    // the same topics the Python WebGUI listens to, for ROS 2 direct code
    auto qos_transient =
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    user_map_sub_ = aux_node_->create_subscription<sensor_msgs::msg::Image>(
        "/webgui/user_map", qos_transient,
        [this](const sensor_msgs::msg::Image::SharedPtr msg) {
          try {
            set_user_map(cv_bridge::toCvShare(msg, "mono8")->image);
          } catch (...) {
          }
        });
    user_map_points_sub_ =
        aux_node_->create_subscription<geometry_msgs::msg::PoseArray>(
            "/webgui/user_map_points", qos_transient,
            [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
              std::vector<std::vector<double>> points;
              points.reserve(msg->poses.size());
              for (const auto &pose : msg->poses)
                points.push_back({pose.position.x, pose.position.y});
              set_user_map_points(points);
            });
    estimated_pose_sub_ =
        aux_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/webgui/estimated_pose", qos_transient,
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
              show_position(msg->pose.position.x, msg->pose.position.y,
                            quat_to_yaw(msg->pose.orientation));
            });
    particles_sub_ =
        aux_node_->create_subscription<geometry_msgs::msg::PoseArray>(
            "/webgui/particles", qos_transient,
            [this](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
              std::vector<std::vector<double>> particles;
              particles.reserve(msg->poses.size());
              for (const auto &pose : msg->poses)
                particles.push_back({pose.position.x, pose.position.y,
                                     quat_to_yaw(pose.orientation)});
              show_particles(particles);
            });

    last_stat_time_ = std::chrono::steady_clock::now();
    stats_timer_ =
        this->create_wall_timer(std::chrono::milliseconds(500),
                                std::bind(&WebGUINode::send_stats, this));
  }

  std::vector<rclcpp::Node::SharedPtr> get_internal_nodes() {
    return {shared_from_this(), odom_node_, aux_node_};
  }

  void set_user_map(const cv::Mat &img) {
    if (img.empty())
      return;

    if (img.rows != MAP_HEIGHT || img.cols != MAP_WIDTH) {
      throw std::invalid_argument("map passed has the wrong dimensions, it has "
                                  "to be 590 pixels high and 590 pixels wide");
    }

    cv::Mat processed_image;
    if (img.channels() == 1) {
      cv::cvtColor(img, processed_image, cv::COLOR_GRAY2BGR);
    } else {
      img.copyTo(processed_image);
    }

    std::lock_guard<std::mutex> lk(img_mtx_);
    processed_image.copyTo(img_buf_);
    image_updated_.store(true);
  }

  void set_user_map_points(const std::vector<std::vector<double>> &points) {
    // every point in meters becomes a black pixel of a white map
    cv::Mat image(MAP_HEIGHT, MAP_WIDTH, CV_8UC1, cv::Scalar(255));
    for (const auto &point : points) {
      if (point.size() < 2)
        continue;
      auto cell = pose_to_map(point[0], point[1], 0.0);
      int col = static_cast<int>(cell[0]);
      int row = static_cast<int>(cell[1]);
      if (col >= 0 && col < MAP_WIDTH && row >= 0 && row < MAP_HEIGHT)
        image.at<uchar>(row, col) = 0;
    }
    set_user_map(image);
  }

  void show_position(double x, double y, double angle) {
    auto cell = to_map(x, y);
    std::lock_guard<std::mutex> lk(user_mtx_);
    user_pose_ = pose_string(cell[1], cell[0], angle);
  }

  void show_particles(const std::vector<std::vector<double>> &particles) {
    json drawn = json::array();
    for (const auto &p : particles) {
      if (p.size() < 3)
        continue;
      auto cell = to_map(p[0], p[1]);
      drawn.push_back({cell[0], cell[1], p[2]});
    }
    std::lock_guard<std::mutex> lk(particles_mtx_);
    particles_ = drawn.dump();
  }

  static std::vector<double> to_map(double x_prime, double y_prime) {
    return {OFFSET_X + SCALE * x_prime, OFFSET_Y - SCALE * y_prime};
  }

  static std::vector<double> pose_to_map(double x_prime, double y_prime,
                                         double yaw_prime) {
    auto cell = to_map(x_prime, y_prime);
    return {std::round(cell[0]), std::round(cell[1]), yaw_prime};
  }

  static std::vector<double> map_to_pose(double map_x, double map_y,
                                         double map_yaw) {
    return {(map_x - OFFSET_X) / SCALE, (OFFSET_Y - map_y) / SCALE, map_yaw};
  }

protected:
  json update_gui() override {
    gui_iterations_++;

    json inner;
    inner["user_map"] = encode_image();

    auto real = odom_node_->getPose3d();
    auto cell = to_map(real.x, real.y);
    inner["real_pose"] = pose_string(cell[1], cell[0], real.yaw);

    {
      std::lock_guard<std::mutex> lk(user_mtx_);
      inner["user_pose"] = user_pose_;
    }
    {
      std::lock_guard<std::mutex> lk(particles_mtx_);
      inner["particles"] = particles_;
    }
    return inner;
  }

private:
  void send_stats() {
    auto now = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed = now - last_stat_time_;

    double current_freq = 0.0;
    if (elapsed.count() > 0.0) {
      current_freq = gui_iterations_.exchange(0) / elapsed.count();
    }
    last_stat_time_ = now;

    json stats;
    stats["brain"] = std::round(current_freq * 10.0) / 10.0;
    stats["gui"] = 30.0;
    stats["rtf"] = rtf_monitor_.get();
    stats["fps"] = -1.0;
    stats["lat"] = -1.0;

    send_to_frontend(stats);
  }

  std::string encode_image() {
    cv::Mat local;
    {
      std::lock_guard<std::mutex> lk(img_mtx_);
      if (!image_updated_.load() || img_buf_.empty())
        return last_image_payload_;

      img_buf_.copyTo(local);
      image_updated_.store(false);
    }

    std::vector<uchar> buf;
    cv::imencode(".jpg", local, buf, {cv::IMWRITE_JPEG_QUALITY, 90});

    json p;
    p["user_map"] = base64_encode(buf.data(), buf.size());
    p["shape"] = std::vector<int>{local.rows, local.cols, local.channels()};

    last_image_payload_ = p.dump();
    return last_image_payload_;
  }

  std::shared_ptr<OdometryNode> odom_node_;
  rclcpp::Node::SharedPtr aux_node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr user_map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr
      user_map_points_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      estimated_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr
      particles_sub_;

  cv::Mat img_buf_;
  std::mutex img_mtx_;
  std::atomic<bool> image_updated_;
  std::string last_image_payload_;

  std::string user_pose_;
  std::mutex user_mtx_;
  std::string particles_ = "[]";
  std::mutex particles_mtx_;

  RTFMonitor rtf_monitor_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  std::atomic<int> gui_iterations_;
  std::chrono::time_point<std::chrono::steady_clock> last_stat_time_;
};

std::shared_ptr<WebGUINode> WebGUI::gui_node_ = nullptr;
std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> WebGUI::executor_ =
    nullptr;
std::thread WebGUI::spin_thread_;

void WebGUI::init() {
  if (gui_node_)
    return;
  gui_node_ = std::make_shared<WebGUINode>();
  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  for (auto &node : gui_node_->get_internal_nodes())
    executor_->add_node(node);
  spin_thread_ = std::thread([]() { executor_->spin(); });
  spin_thread_.detach();
}

void WebGUI::set_user_map(const cv::Mat &image) {
  if (gui_node_)
    gui_node_->set_user_map(image);
}

void WebGUI::set_user_map_points(
    const std::vector<std::vector<double>> &points) {
  if (gui_node_)
    gui_node_->set_user_map_points(points);
}

void WebGUI::show_position(double x, double y, double angle) {
  if (gui_node_)
    gui_node_->show_position(x, y, angle);
}

void WebGUI::show_particles(const std::vector<std::vector<double>> &particles) {
  if (gui_node_)
    gui_node_->show_particles(particles);
}

std::vector<double> WebGUI::pose_to_map(double x_prime, double y_prime,
                                        double yaw_prime) {
  return WebGUINode::pose_to_map(x_prime, y_prime, yaw_prime);
}

std::vector<double> WebGUI::map_to_pose(double map_x, double map_y,
                                        double map_yaw) {
  return WebGUINode::map_to_pose(map_x, map_y, map_yaw);
}
