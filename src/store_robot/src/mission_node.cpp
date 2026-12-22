#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Status = BT::NodeStatus;
using Trigger = std_srvs::srv::Trigger;

constexpr double kPi = 3.14159265358979323846;

struct Point {
  double x;
  double y;
};

struct TrackedPose {
  Point position;
  double yaw;
  Clock::time_point time;
};

double yawOf(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

constexpr std::array<Point, 3> kRoute{{{6.4, 0.0}, {6.4, 4.1}, {4.5, 4.1}}};
constexpr double kCruiseSpeed = 0.7;
constexpr double kSlowDistance = 1.8;
constexpr double kStopDistance = 0.95;
constexpr double kPathHalfWidth = 0.65;
constexpr double kClearanceMargin = 0.15;
enum class Phase { Greeting, Directions, Navigation, Arrival };

class Mission;

class Say : public BT::StatefulActionNode {
 public:
  Say(const std::string &name, const BT::NodeConfig &config, Mission *mission, Phase phase)
      : BT::StatefulActionNode(name, config), mission_(*mission), phase_(phase) {}
  static BT::PortsList providedPorts() { return {}; }

 private:
  Status onStart() override;
  Status onRunning() override;
  void onHalted() override;
  Mission &mission_;
  Phase phase_;
  Clock::time_point deadline_;
};

class Drive : public BT::StatefulActionNode {
 public:
  Drive(const std::string &name, const BT::NodeConfig &config, Mission *mission)
      : BT::StatefulActionNode(name, config), mission_(*mission) {}
  static BT::PortsList providedPorts() { return {}; }

 private:
  Status onStart() override;
  Status onRunning() override;
  void onHalted() override;
  Mission &mission_;
};

class Interrupt : public BT::StatefulActionNode {
 public:
  Interrupt(const std::string &name, const BT::NodeConfig &config, Mission *mission)
      : BT::StatefulActionNode(name, config), mission_(*mission) {}
  static BT::PortsList providedPorts() { return {}; }

 private:
  Status onStart() override;
  Status onRunning() override;
  void onHalted() override;
  Mission &mission_;
  Clock::time_point deadline_;
  bool answered_ = false;
};

class Mission : public rclcpp::Node {
 public:
  Mission() : Node("store_mission") {
    velocity_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    status_ = create_publisher<std_msgs::msg::String>("/store/status",
                                                    rclcpp::QoS(20).transient_local());
    speech_ = create_publisher<std_msgs::msg::String>("/store/speech", 10);
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          const auto &pose = message->pose.pose;
          position_ = {pose.position.x, pose.position.y};
          yaw_ = yawOf(pose.orientation);
          odom_time_ = Clock::now();
        });
    robot_pose_sub_ = trackPose("/store/ground_truth", robot_pose_);
    customer_pose_sub_ = trackPose("/store/customer_pose", customer_pose_);
    barge_in_ = create_subscription<std_msgs::msg::String>(
        "/store/barge_in", 10, [this](std_msgs::msg::String::ConstSharedPtr message) {
          if (active_ && !interruption_ && !message->data.empty()) {
            interruption_ = message->data;
          }
        });
    guide_ = create_service<Trigger>(
        "/store/guide", [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          if (active_ || completed_ || !freshOdometry()) {
            res->message = active_ ? "Görev zaten çalışıyor." :
                completed_ ? "Rota tamamlandı. Yeni gösteri için simülasyonu yeniden başlatın." :
                             "Gazebo odometrisi henüz hazır değil.";
            return;
          }
          active_ = true;
          res->success = true;
          res->message = "Rehberlik görevi başladı.";
        });

    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<Say>("Welcome", this, Phase::Greeting);
    factory.registerNodeType<Say>("DescribeRoute", this, Phase::Directions);
    factory.registerNodeType<Drive>("FollowRoute", this);
    factory.registerNodeType<Say>("Arrive", this, Phase::Arrival);
    factory.registerNodeType<Interrupt>("AnswerInterruption", this);
    factory.registerSimpleCondition("HasInterruption", [this](BT::TreeNode &) {
      return interruption_ ? Status::SUCCESS : Status::FAILURE;
    });
    const auto tree_file = declare_parameter<std::string>("tree_file", "");
    tree_ = factory.createTreeFromFile(tree_file);
    timer_ = create_wall_timer(50ms, [this]() {
      if (!ready_ && freshOdometry()) {
        ready_ = true;
        report("READY", "Gazebo odometrisi hazır. Müşteri bekleniyor.");
      }
      if (active_ && tree_.tickExactlyOnce() == Status::SUCCESS && said(Phase::Arrival)) {
        active_ = false;
        completed_ = true;
        stopRobot();
        report("MISSION_COMPLETE", "Görev tamamlandı.");
      }
    });
  }

  void report(const std::string &event, const std::string &caption) {
    std_msgs::msg::String message;
    message.data = event + "|" + caption;
    status_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", message.data.c_str());
  }

  void speak(const std::string &line) {
    std_msgs::msg::String message;
    message.data = line;
    speech_->publish(message);
  }

  void stopRobot() { velocity_->publish(geometry_msgs::msg::Twist{}); }

  bool said(Phase phase) const { return spoken_[static_cast<std::size_t>(phase)]; }
  void markSaid(Phase phase) { spoken_[static_cast<std::size_t>(phase)] = true; }

  void startPhase(Phase phase) { phase_ = phase; }

  Status driveStep() {
    if (!freshOdometry()) {
      stopRobot();
      return Status::RUNNING;
    }
    if (waypoint_ == kRoute.size()) {
      stopRobot();
      return Status::SUCCESS;
    }

    const double speed_limit = customerSpeedLimit();
    if (speed_limit == 0.0) {
      stopRobot();
      return Status::RUNNING;
    }

    const auto &goal = kRoute[waypoint_];
    const double dx = goal.x - position_.x;
    const double dy = goal.y - position_.y;
    const double distance = std::hypot(dx, dy);
    if (distance < 0.16) {
      ++waypoint_;
      stopRobot();
      return Status::RUNNING;
    }

    const double turn = std::remainder(std::atan2(dy, dx) - yaw_, 2.0 * kPi);
    geometry_msgs::msg::Twist command;
    command.angular.z = std::clamp(2.4 * turn, -1.5, 1.5);
    if (std::abs(turn) < 0.22) {
      command.linear.x = std::min(std::clamp(distance, 0.12, kCruiseSpeed), speed_limit);
    }
    velocity_->publish(command);
    return Status::RUNNING;
  }

  void startDrive() {
    startPhase(Phase::Navigation);
    if (!driving_) {
      driving_ = true;
      report("NAVIGATING", "Robot dizüstü bilgisayar reyonuna ilerliyor.");
    } else if (waypoint_ < kRoute.size()) {
      report("NAVIGATION_RESUMED", "Aynı rota sürüyor. Ara hedef: " +
          std::to_string(waypoint_ + 1) + "/" + std::to_string(kRoute.size()));
    }
  }

  bool driveComplete() const { return waypoint_ == kRoute.size(); }

  void beginInterruption() {
    stopRobot();
    speak("");
    const std::string phase = phase_ == Phase::Navigation
        ? "Hareket durdu, rota konumu korundu. Ara hedef: " +
              std::to_string(waypoint_ + 1) + "/" + std::to_string(kRoute.size())
        : "Robotun konuşması kesildi.";
    report("BARGE_IN", phase);
  }

  std::string replyToInterruption() const {
    if (*interruption_ == "aksesuar") {
      return "Aksesuar reyonu sağdaki raflarda.";
    }
    return "Sizi dinledim. Reyon yönlendirmesine devam ediyorum.";
  }

  void clearInterruption() { interruption_.reset(); }

 private:
  using PoseMessage = tf2_msgs::msg::TFMessage;
  enum class Yield { Clear, Slowing, Stopped };

  rclcpp::Subscription<PoseMessage>::SharedPtr trackPose(
      const char *topic, std::optional<TrackedPose> &pose) {
    return create_subscription<PoseMessage>(topic, 10, [&pose](PoseMessage::ConstSharedPtr message) {
      // Both Gazebo pose publishers are configured to return only their model pose.
      if (!message->transforms.empty()) {
        const auto &transform = message->transforms.front().transform;
        pose = TrackedPose{{transform.translation.x, transform.translation.y},
                           yawOf(transform.rotation), Clock::now()};
      }
    });
  }

  double customerSpeedLimit() {
    const auto now = Clock::now();
    if (!robot_pose_ || !customer_pose_ || now - robot_pose_->time >= 1s ||
        now - customer_pose_->time >= 1s) {
      return 0.0;
    }
    const double dx = customer_pose_->position.x - robot_pose_->position.x;
    const double dy = customer_pose_->position.y - robot_pose_->position.y;
    const double cos_yaw = std::cos(robot_pose_->yaw);
    const double sin_yaw = std::sin(robot_pose_->yaw);
    const double ahead = dx * cos_yaw + dy * sin_yaw;
    const double lateral = std::abs(dy * cos_yaw - dx * sin_yaw);
    // Wait for extra clearance before restarting to avoid stop/start oscillation.
    const double margin = yield_ == Yield::Stopped ? kClearanceMargin : 0.0;
    const bool in_path = ahead >= 0.0 && lateral < kPathHalfWidth + margin;
    if (in_path && ahead <= kStopDistance + margin) {
      if (yield_ != Yield::Stopped) {
        yield_ = Yield::Stopped;
        report("YIELD_STOP", "Müşteri yolun önünde. Robot durdu.");
      }
      return 0.0;
    }
    if (yield_ == Yield::Stopped) {
      report("YIELD_RESUMED", "Yol açıldı. Aynı ara hedef: " +
          std::to_string(waypoint_ + 1) + "/" + std::to_string(kRoute.size()));
      yield_ = Yield::Clear;
    }
    if (in_path && ahead < kSlowDistance) {
      if (yield_ != Yield::Slowing) {
        report("YIELD_SLOW", "Müşteri koridorda. Robot yavaşlıyor.");
        yield_ = Yield::Slowing;
      }
      const double fraction = (ahead - kStopDistance) / (kSlowDistance - kStopDistance);
      return std::clamp(kCruiseSpeed * fraction, 0.18, kCruiseSpeed);
    }
    yield_ = Yield::Clear;
    return kCruiseSpeed;
  }

  bool freshOdometry() const {
    return odom_time_ && Clock::now() - *odom_time_ < 1s;
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr speech_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<PoseMessage>::SharedPtr robot_pose_sub_;
  rclcpp::Subscription<PoseMessage>::SharedPtr customer_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr barge_in_;
  rclcpp::Service<Trigger>::SharedPtr guide_;
  rclcpp::TimerBase::SharedPtr timer_;
  BT::Tree tree_;
  Point position_{};
  double yaw_ = 0.0;
  std::optional<Clock::time_point> odom_time_;
  std::optional<TrackedPose> robot_pose_;
  std::optional<TrackedPose> customer_pose_;
  std::optional<std::string> interruption_;
  std::array<bool, 4> spoken_{};
  Phase phase_ = Phase::Greeting;
  Yield yield_ = Yield::Clear;
  std::size_t waypoint_ = 0;
  bool ready_ = false;
  bool active_ = false;
  bool driving_ = false;
  bool completed_ = false;
};

Status Say::onStart() {
  if (mission_.said(phase_)) {
    return Status::SUCCESS;
  }
  mission_.startPhase(phase_);
  const char *event;
  const char *line;
  std::chrono::milliseconds duration;
  switch (phase_) {
    case Phase::Greeting:
      event = "WELCOME";
      line = "Hoş geldiniz, size yardımcı olabilirim.";
      duration = 2700ms;
      break;
    case Phase::Directions:
      event = "DIRECTIONS";
      line = "Dizüstü bilgisayar reyonuna gidelim. Önce koridoru takip edeceğiz, sonra sola döneceğiz.";
      duration = 6500ms;
      break;
    case Phase::Arrival:
      event = "ARRIVED";
      line = "Dizüstü bilgisayar reyonuna ulaştık.";
      duration = 2500ms;
      break;
    default:
      throw std::logic_error("Invalid phase for speech action");
  }
  mission_.speak(line);
  mission_.report(event, line);
  deadline_ = Clock::now() + duration;
  return Status::RUNNING;
}

Status Say::onRunning() {
  if (Clock::now() < deadline_) {
    return Status::RUNNING;
  }
  mission_.markSaid(phase_);
  return Status::SUCCESS;
}

void Say::onHalted() { mission_.speak(""); }

Status Drive::onStart() {
  if (mission_.driveComplete()) {
    return Status::SUCCESS;
  }
  mission_.startDrive();
  return mission_.driveStep();
}

Status Drive::onRunning() { return mission_.driveStep(); }

void Drive::onHalted() { mission_.stopRobot(); }

Status Interrupt::onStart() {
  answered_ = false;
  mission_.beginInterruption();
  deadline_ = Clock::now() + 320ms;
  return Status::RUNNING;
}

Status Interrupt::onRunning() {
  mission_.stopRobot();
  if (Clock::now() < deadline_) {
    return Status::RUNNING;
  }
  if (!answered_) {
    answered_ = true;
    const auto line = mission_.replyToInterruption();
    mission_.speak(line);
    mission_.report("ANSWER", line);
    deadline_ = Clock::now() + 2600ms;
    return Status::RUNNING;
  }
  mission_.clearInterruption();
  return Status::SUCCESS;
}

void Interrupt::onHalted() {
  mission_.clearInterruption();
  mission_.speak("");
  mission_.stopRobot();
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mission>());
  rclcpp::shutdown();
}
