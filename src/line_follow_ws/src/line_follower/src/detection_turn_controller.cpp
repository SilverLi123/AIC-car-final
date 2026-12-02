#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <ai_msgs/msg/perception_targets.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "line_follower/ring_digit_pass.hpp"
#include "line_follower/ring_opt_helpers.hpp"
#include "line_follower/track_digit_decision.hpp"

namespace ring_digit = line_follower::ring_digit;

namespace
{
constexpr double kDefaultConfThreshold = 0.35;
constexpr int kDefaultDetFrameWidth = 640;
constexpr int kDefaultDetFrameHeight = 480;
constexpr int kDefaultFrameWindow = 2;
constexpr double kDefaultTurnCooldown = 1.0;
constexpr double kDefaultTurnDuration = 0.46;
constexpr double kDefaultTurnLinear = 0.20;
constexpr double kDefaultYawGain = 1.65;
constexpr double kDefaultMaxYaw = 1.15;
constexpr double kDefaultYAlignTolerance = 0.025;
constexpr double kDefaultTurnDirectionSign = -1.0;  // 正值时 digit 在右转右，负值则相反
constexpr double kDefaultCentroidTimeout = 0.5;
constexpr const char * kDefaultLineCentroidTopic = "line_follower/centroid";
constexpr const char * kDefaultStateTopic = "line_follower/track_state";
constexpr const char * kDefaultStartTopic = "line_follower/start_cmd";
}  // namespace

class DetectionTurnController : public rclcpp::Node
{
public:
  DetectionTurnController()
  : Node("detection_turn_controller")
  {
    detection_topic_ = this->declare_parameter<std::string>("detection_topic", "hobot_dnn_detection");
    state_topic_ = this->declare_parameter<std::string>("state_topic", kDefaultStateTopic);
    start_topic_ = this->declare_parameter<std::string>("start_topic", kDefaultStartTopic);
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel_detection");

    conf_threshold_ = this->declare_parameter<double>("confidence_threshold", kDefaultConfThreshold);
    det_frame_width_ = this->declare_parameter<int>("det_frame_width", kDefaultDetFrameWidth);
    det_frame_height_ = this->declare_parameter<int>("det_frame_height", kDefaultDetFrameHeight);
    frame_window_ = std::max<int>(1, static_cast<int>(this->declare_parameter<int>("frame_window", kDefaultFrameWindow)));
    turn_cooldown_ = this->declare_parameter<double>("turn_cooldown", kDefaultTurnCooldown);
    turn_duration_ = this->declare_parameter<double>("turn_duration", kDefaultTurnDuration);
    turn_linear_ = this->declare_parameter<double>("turn_linear", kDefaultTurnLinear);
    yaw_gain_ = this->declare_parameter<double>("yaw_gain", kDefaultYawGain);
    max_yaw_rate_ = this->declare_parameter<double>("max_yaw_rate", kDefaultMaxYaw);
    y_align_tolerance_ = std::max(0.01, this->declare_parameter<double>("y_align_tolerance", kDefaultYAlignTolerance));
    turn_direction_sign_ = this->declare_parameter<double>("turn_direction_sign", kDefaultTurnDirectionSign);

    // Spatial-temporal multi-track voting & dual-badge sync parameters
    track_timeout_ = std::max(0.1, this->declare_parameter<double>("track_timeout", 0.45));
    dual_track_hold_time_ = std::max(0.0, this->declare_parameter<double>("dual_track_hold_time", 0.30));
    border_margin_x_ = std::clamp(this->declare_parameter<double>("border_margin_x", 0.16), 0.02, 0.30);
    min_track_y_ = std::clamp(this->declare_parameter<double>("min_track_y", 0.45), 0.0, 0.90);
    obs_window_size_ = std::clamp(static_cast<int>(this->declare_parameter<int>("obs_window_size", 14)), 3, 30);
    zone_gold_cy_ = std::clamp(this->declare_parameter<double>("zone_gold_cy", 0.62), 0.40, 0.85);
    cross_below_margin_ = std::clamp(this->declare_parameter<double>("cross_below_margin", 0.14), 0.02, 0.30);
    border_early_margin_ = std::clamp(this->declare_parameter<double>("border_early_margin", 0.16), 0.01, 0.25);
    min_winner_share_ = std::clamp(this->declare_parameter<double>("min_winner_share", 0.50), 0.0, 1.0);
    min_winner_count_ = std::max<int>(1, static_cast<int>(this->declare_parameter<int>("min_winner_count", 2)));
    min_winner_conf_ = std::clamp(this->declare_parameter<double>("min_winner_conf", 0.55), 0.0, 1.0);
    min_normal_dy_travel_ = std::clamp(this->declare_parameter<double>("min_normal_dy_travel", 0.02), 0.0, 0.25);
    min_border_obs_ = std::max<int>(1, static_cast<int>(this->declare_parameter<int>("min_border_obs", 3)));
    min_turn_x_diff_ = std::clamp(this->declare_parameter<double>("min_turn_x_diff", 0.08), 0.0, 0.35);
    trigger_y_offset_ = std::clamp(this->declare_parameter<double>("trigger_y_offset", 0.0), -0.30, 0.30);
    // 兼容 16:28 v2 YAML 中的 enable_digit_centering 字段；与 enable_inlane_centering 严格解耦。
    enable_digit_centering_ = this->declare_parameter<bool>("enable_digit_centering", true);
    // 可选：接管转向时以车头中心 0.50 作为横向参考点，避免弯道减掉 road centroid 导致转向不足。
    use_image_center_ref_ = this->declare_parameter<bool>("use_image_center_ref", false);
    // 仅用于直道/车道内并排数字的闭环居中压数字实验；默认关闭，避免干扰正常开环转向。
    enable_inlane_centering_ = this->declare_parameter<bool>("enable_inlane_centering", false);
    enable_pair_early_commit_ = this->declare_parameter<bool>("enable_pair_early_commit", false);
    enable_turn_target_tracking_ = this->declare_parameter<bool>("enable_turn_target_tracking", false);
    pair_early_margin_ = std::clamp(this->declare_parameter<double>("pair_early_margin", 0.070), 0.0, 0.14);
    inlane_yaw_gain_ = std::clamp(this->declare_parameter<double>("inlane_yaw_gain", 3.60), 0.5, 6.0);
    inlane_max_yaw_rate_ =
      std::clamp(this->declare_parameter<double>("inlane_max_yaw_rate", 0.0), 0.0, 2.0);
    inlane_turn_linear_ = std::clamp(this->declare_parameter<double>("inlane_turn_linear", 0.22), 0.08, 0.40);
    inlane_turn_duration_ = std::clamp(this->declare_parameter<double>("inlane_turn_duration", 1.75), 0.5, 3.0);
    inlane_rollover_hold_ = std::clamp(this->declare_parameter<double>("inlane_rollover_hold", 0.95), 0.2, 1.8);
    inlane_edge_guard_ = std::clamp(this->declare_parameter<double>("inlane_edge_guard", 0.28), 0.10, 0.45);
    inlane_min_sec_after_yellow_ =
      std::clamp(this->declare_parameter<double>("inlane_min_sec_after_yellow", 0.0), 0.0, 10.0);
    fork_split_max_sec_after_yellow_ =
      std::clamp(this->declare_parameter<double>("fork_split_max_sec_after_yellow", 0.0), 0.0, 10.0);
    fork_right_min_yaw_ =
      std::clamp(this->declare_parameter<double>("fork_right_min_yaw", 0.0), 0.0, 2.0);
    digit_slowdown_topic_ = this->declare_parameter<std::string>(
      "digit_slowdown_topic", "line_follower/digit_slowdown");
    digit_slowdown_min_y_ =
      std::clamp(this->declare_parameter<double>("digit_slowdown_min_y", 0.44), 0.20, 0.80);
    require_start_signal_ = this->declare_parameter<bool>("require_start_signal", true);
    enable_ring_digit_pass_ = this->declare_parameter<bool>("enable_ring_digit_pass", false);
    if (enable_ring_digit_pass_) {
      configure_ring_digit_pass();
    }

    line_centroid_topic_ = this->declare_parameter<std::string>(
      "line_centroid_topic", kDefaultLineCentroidTopic);
    centroid_timeout_ = this->declare_parameter<double>("centroid_timeout", kDefaultCentroidTimeout);

    const auto now = this->now();
    turning_end_time_ = now;
    turn_cooldown_until_ = now;
    last_centroid_time_ = now - rclcpp::Duration::from_seconds(10.0);
    hold_start_time_ = now;
    active_target_last_seen_ = now;
    last_yellow_resume_time_ = now;

    detection_sub_ = this->create_subscription<ai_msgs::msg::PerceptionTargets>(
      detection_topic_, rclcpp::QoS(10).best_effort(),
      std::bind(&DetectionTurnController::detection_callback, this, std::placeholders::_1));

    centroid_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      line_centroid_topic_, rclcpp::QoS(10),
      std::bind(&DetectionTurnController::centroid_callback, this, std::placeholders::_1));

    state_sub_ = this->create_subscription<std_msgs::msg::String>(
      state_topic_, rclcpp::QoS(10),
      std::bind(&DetectionTurnController::state_callback, this, std::placeholders::_1));

    start_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      start_topic_, rclcpp::QoS(10),
      std::bind(&DetectionTurnController::start_callback, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    if (!digit_slowdown_topic_.empty()) {
      digit_slowdown_pub_ = this->create_publisher<std_msgs::msg::Bool>(digit_slowdown_topic_, 10);
    }

    publish_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&DetectionTurnController::on_timer, this));

    RCLCPP_INFO(
      get_logger(),
      "Detection turn controller (multi-track) listening '%s', start '%s', centroid '%s', "
      "publishing '%s' (conf>=%.2f, win_conf>=%.2f, min_obs=%d, dy>=%.2f, y_off=%.2f, dur=%.2fs, hold=%.2fs)",
      detection_topic_.c_str(), start_topic_.c_str(), line_centroid_topic_.c_str(),
      cmd_vel_topic_.c_str(), conf_threshold_, min_winner_conf_, frame_window_,
      min_normal_dy_travel_, trigger_y_offset_, turn_duration_, dual_track_hold_time_);
  }

private:
  struct TrackObs
  {
    rclcpp::Time stamp;
    int digit;
    double conf;
    double cx;
    double cy;
  };

  struct DigitTrack
  {
    int id{0};
    double cx{0.0};
    double cy{0.0};
    double first_cy{0.0};
    double max_cy{0.0};
    rclcpp::Time first_t;
    rclcpp::Time last_t;
    std::deque<TrackObs> obs;
  };

  using TrackEval = line_follower::TrackEval;

  struct TimedOdom
  {
    rclcpp::Time stamp;
    ring_digit::Pose pose;
  };

  void configure_ring_digit_pass()
  {
    const auto h = declare_parameter<std::vector<double>>(
      "ring_ground_homography", std::vector<double>{});
    if (det_frame_width_ != 640 || det_frame_height_ != 480 || h.size() != 9 ||
      !std::all_of(h.begin(), h.end(), [](double x) {return std::isfinite(x);}) ||
      std::abs(h[0]) < 1e-8)
    {
      throw std::invalid_argument("Ring digit pass needs a valid 640x480 ground homography");
    }
    std::copy(h.begin(), h.end(), ring_ground_.h.begin());
    ring_front_offset_ = declare_parameter<double>("ring_front_offset_m", 0.155);
    ring_rear_offset_ = declare_parameter<double>("ring_rear_offset_m", 0.069657);
    ring_far_edge_padding_ = declare_parameter<double>("ring_far_edge_padding_m", 0.05);
    if (!(ring_front_offset_ > 0.0 && ring_front_offset_ < 0.5 &&
      ring_rear_offset_ > 0.0 && ring_rear_offset_ < 0.5 &&
      ring_far_edge_padding_ >= 0.02 && ring_far_edge_padding_ < 0.15) ||
      !ring_ground_.project(320.0, 370.0))
    {
      throw std::invalid_argument("Ring digit pass ground calibration is invalid");
    }
    ring_pass_speed_ = std::clamp(declare_parameter<double>("ring_digit_pass_speed", 0.22), 0.12, 0.40);
    ring_roll_lock_sec_ = std::clamp(
      declare_parameter<double>("ring_digit_roll_lock_sec", 0.30), 0.10, 0.60);
    ring_roll_lock_dist_m_ = std::clamp(
      declare_parameter<double>("ring_digit_roll_lock_dist_m", 0.0), 0.0, 0.35);
    ring_soft_edge_start_ = std::clamp(
      declare_parameter<double>("ring_digit_soft_edge_start", 0.0), 0.0, 0.40);
    ring_soft_edge_full_ = std::clamp(
      declare_parameter<double>("ring_digit_soft_edge_full", 0.0), 0.0, 0.45);
    const auto odom_topic = declare_parameter<std::string>("ring_digit_odom_topic", "/odom");
    ring_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const rclcpp::Time stamp(msg->header.stamp);
        const auto & p = msg->pose.pose.position;
        const auto & q = msg->pose.pose.orientation;
        const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (stamp.nanoseconds() <= 0 || !std::isfinite(p.x) || !std::isfinite(p.y) ||
          !(norm > 0.9 && norm < 1.1))
        {
          return;
        }
        const double yaw = std::atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z));
        if (!ring_odom_.empty()) {
          const auto & prev = ring_odom_.back();
          const double dt = (stamp - prev.stamp).seconds();
          if (dt <= 0.0) {
            return;
          }
          if (dt > 0.30 || std::hypot(p.x - prev.pose.x, p.y - prev.pose.y) > 0.04 + 1.5 * dt) {
            end_ring_pass("odom discontinuity");
            ring_odom_.clear();
          }
        }
        ring_odom_.push_back({stamp, {p.x, p.y, yaw}});
        while (ring_odom_.size() > 32) {
          ring_odom_.pop_front();
        }
      });
  }

  static int parse_digit_label(const std::string & label)
  {
    if (label.empty()) {
      return -1;
    }
    size_t start = (label[0] == 'd' || label[0] == 'D') ? 1 : 0;
    if (start >= label.size()) {
      return -1;
    }
    for (size_t i = start; i < label.size(); ++i) {
      if (!std::isdigit(static_cast<unsigned char>(label[i]))) {
        return -1;
      }
    }
    int value = -1;
    try {
      value = std::stoi(label.substr(start));
    } catch (...) {
      return -1;
    }
    if (value >= 1 && value <= 8) {
      return value;
    }
    return -1;
  }

  void clear_tracks()
  {
    tracks_.clear();
    hold_active_ = false;
  }

  void publish_digit_slowdown(bool active, bool force_off = false)
  {
    if (!digit_slowdown_pub_) {
      digit_slowdown_active_ = false;
      digit_slowdown_hold_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      return;
    }
    const rclcpp::Time now = this->now();
    if (active) {
      digit_slowdown_hold_until_ = now + rclcpp::Duration::from_seconds(0.28);
      std_msgs::msg::Bool msg;
      msg.data = true;
      digit_slowdown_pub_->publish(msg);
      digit_slowdown_active_ = true;
    } else if (!force_off && digit_slowdown_active_ && now < digit_slowdown_hold_until_) {
      std_msgs::msg::Bool msg;
      msg.data = true;
      digit_slowdown_pub_->publish(msg);
    } else {
      if (digit_slowdown_active_) {
        std_msgs::msg::Bool msg;
        msg.data = false;
        digit_slowdown_pub_->publish(msg);
      }
      digit_slowdown_active_ = false;
      digit_slowdown_hold_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
  }

  void start_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const bool new_state = msg->data;
    if (new_state == start_enabled_) {
      return;
    }
    start_enabled_ = new_state;
    clear_tracks();
    if (!start_enabled_) {
      end_ring_pass("manual pause");
      ring_seen_first_yellow_ = false;
      turning_ = false;
      inlane_centering_active_ = false;
      inlane_rollover_active_ = false;
      target_tracking_active_ = false;
      target_tracking_centered_ = false;
      active_target_cx_rate_ = 0.0;
      yellow_stopped_ = false;
      has_yellow_resume_ = false;
      turn_cooldown_until_ = this->now();
      publish_digit_slowdown(false, true);
    }
  }

  void centroid_callback(const geometry_msgs::msg::Point::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    last_centroid_norm_x_ = std::clamp(static_cast<double>(msg->x), 0.0, 1.0);
    last_centroid_norm_y_ = std::clamp(static_cast<double>(msg->y), 0.0, 1.0);
    last_centroid_time_ = this->now();
  }

  void state_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const auto & s = msg->data;
    if (s == "yellow_line_detected") {
      // 黄线触发：闭锁并在黄停期间清空数字轨迹，防止停车静止阶段积累远处误检或终点 END 字母。
      yellow_stopped_ = true;
      if (start_enabled_) {
        ring_seen_first_yellow_ = true;
      }
      end_ring_pass("yellow stop");
      clear_tracks();
      turning_ = false;
      inlane_centering_active_ = false;
      inlane_rollover_active_ = false;
      target_tracking_active_ = false;
      target_tracking_centered_ = false;
      active_target_cx_rate_ = 0.0;
      turn_cooldown_until_ = this->now();
      publish_digit_slowdown(false, true);
    } else if (s == "tracking") {
      if (yellow_stopped_) {
        yellow_stopped_ = false;
        last_yellow_resume_time_ = this->now();
        has_yellow_resume_ = true;
        clear_tracks();
      }
    }
  }

  static TrackEval evaluate_track(
    const DigitTrack & tr,
    double y_ref,
    double y_tol,
    double cross_below,
    double border_margin_x,
    double border_early,
    double min_normal_dy_travel,
    int min_border_obs,
    double min_vote_confidence,
    double zone_gold_cy = 0.62)
  {
    return line_follower::evaluate_digit_track(
      tr, y_ref, y_tol, cross_below, border_margin_x, border_early,
      min_normal_dy_travel, min_border_obs, zone_gold_cy, min_vote_confidence);
  }

  void detection_callback(const ai_msgs::msg::PerceptionTargets::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const rclcpp::Time now = this->now();

    if ((require_start_signal_ && !start_enabled_) || yellow_stopped_) {
      clear_tracks();
      publish_digit_slowdown(false, true);
      return;
    }

    if (enable_ring_digit_pass_) {
      // On Ring the first pair is physically beyond the opening stop line.
      if (!ring_seen_first_yellow_) {
        return;
      }
      const rclcpp::Time stamp(msg->header.stamp);
      if (stamp.nanoseconds() <= 0 || (now - stamp).seconds() > 0.22 ||
        (stamp - now).seconds() > 0.02 ||
        (ring_last_detection_stamp_.nanoseconds() > 0 && stamp <= ring_last_detection_stamp_))
      {
        return;
      }
      ring_last_detection_stamp_ = stamp;
    }
    if (ring_pass_active_) {
      update_ring_target(*msg, now);
      return;
    }
    if (turning_) {
      publish_digit_slowdown(false, true);
      if (!inlane_centering_active_ && target_tracking_active_ &&
          now < turning_end_time_)
      {
        const bool centroid_ready = (now - last_centroid_time_).seconds() <= centroid_timeout_;
        const double turn_elapsed = (now - turning_start_time_).seconds();
        const bool road_crossed_opposite =
          centroid_ready && turn_elapsed >= 0.16 &&
          ((active_turn_dir_ < 0.0 && last_centroid_norm_x_ <= 0.475) ||
           (active_turn_dir_ > 0.0 && last_centroid_norm_x_ >= 0.525));
        const bool target_exited_fov =
          turn_elapsed >= 0.18 &&
          active_target_cy_ >= 0.72 &&
          (now - active_target_last_seen_).seconds() >= 0.09;
        if (road_crossed_opposite || target_exited_fov) {
          turning_ = false;
          target_tracking_active_ = false;
          target_tracking_centered_ = false;
          return;
        }
        if (target_tracking_centered_) {
          return;
        }
        const double fw = det_frame_width_ > 0 ? static_cast<double>(det_frame_width_) : 640.0;
        const double fh = det_frame_height_ > 0 ? static_cast<double>(det_frame_height_) : 480.0;
        double best_dist = 0.16;
        double live_cx = -1.0;
        double live_cy = 0.0;
        for (const auto & target : msg->targets) {
          for (const auto & roi : target.rois) {
            if (roi.rect.width <= 0 || roi.rect.height <= 0 || roi.confidence < conf_threshold_) {
              continue;
            }
            if (parse_digit_label(roi.type) <= 0) {
              continue;
            }
            const double cx = std::clamp(
              (static_cast<double>(roi.rect.x_offset) + static_cast<double>(roi.rect.width) * 0.5) / fw,
              0.0, 1.0);
            const double cy = std::clamp(
              (static_cast<double>(roi.rect.y_offset) + static_cast<double>(roi.rect.height) * 0.5) / fh,
              0.0, 1.0);
            if (cy < active_target_cy_ - 0.04 || cy > 0.94) {
              continue;
            }
            const double dist = std::hypot(cx - active_target_cx_, cy - active_target_cy_);
            if (dist < best_dist) {
              best_dist = dist;
              live_cx = cx;
              live_cy = cy;
            }
          }
        }
        if (live_cx >= 0.0) {
          active_target_cx_ = live_cx;
          active_target_cy_ = std::max(active_target_cy_, live_cy);
          active_target_last_seen_ = now;
          const double ref_x = use_image_center_ref_ ? 0.50 : last_centroid_norm_x_;
          double live_yaw = turning_cmd_.angular.z;
          const bool centered = line_follower::compute_live_target_turn_yaw(
            live_cx, ref_x, turn_direction_sign_, yaw_gain_, max_yaw_rate_,
            active_turn_dir_, &live_yaw, active_initial_abs_yaw_);
          turning_cmd_.angular.z = live_yaw;
          if (centered) {
            target_tracking_centered_ = true;
            const auto roll_end = now + rclcpp::Duration::from_seconds(0.14);
            if (roll_end < turning_end_time_) {
              turning_end_time_ = roll_end;
              turn_cooldown_until_ = turning_end_time_ + rclcpp::Duration::from_seconds(turn_cooldown_);
            }
          }
          cmd_pub_->publish(turning_cmd_);
        }
        return;
      }
      // 仅对车道内并排数字启用闭环居中 + 滚压直行（岔口 border-early 保持原版开环不变）
      if (inlane_centering_active_ && now < turning_end_time_) {
        const double fw = det_frame_width_ > 0 ? static_cast<double>(det_frame_width_) : 640.0;
        const double fh = det_frame_height_ > 0 ? static_cast<double>(det_frame_height_) : 480.0;

        // 边界安全护栏：若车身已接近黑线边缘（道路质心偏移超限），立即回正角速度防压线
        const double lane_offset = last_centroid_norm_x_ - 0.50;
        const bool near_edge_left = (turning_cmd_.angular.z > 0.05 && lane_offset > inlane_edge_guard_);
        const bool near_edge_right = (turning_cmd_.angular.z < -0.05 && lane_offset < -inlane_edge_guard_);
        if (near_edge_left || near_edge_right) {
          turning_cmd_.angular.z = 0.0;
          if (inlane_rollover_active_) {
            turning_ = false;
            inlane_centering_active_ = false;
            inlane_rollover_active_ = false;
            active_target_cx_rate_ = 0.0;
            return;
          }
          cmd_pub_->publish(turning_cmd_);
          return;
        }

        if (inlane_rollover_active_) {
          return;
        }

        // 在当前帧中按空间最近邻追踪已选定的目标数字（不切换目标）
        double best_dist = ((now - active_target_last_seen_).seconds() >= 0.12) ? 0.28 : 0.22;
        double live_cx = -1.0;
        double live_cy = 0.0;
        for (const auto & target : msg->targets) {
          for (const auto & roi : target.rois) {
            if (roi.rect.width <= 0 || roi.rect.height <= 0 || roi.confidence < conf_threshold_) {
              continue;
            }
            const int d = parse_digit_label(roi.type);
            if (d <= 0) {
              continue;
            }
            const double cx = std::clamp(
              (static_cast<double>(roi.rect.x_offset) + static_cast<double>(roi.rect.width) * 0.5) / fw,
              0.0, 1.0);
            const double cy = std::clamp(
              (static_cast<double>(roi.rect.y_offset) + static_cast<double>(roi.rect.height) * 0.5) / fh,
              0.0, 1.0);
            if (cy < 0.55 || cy > 0.94) {
              continue;
            }
            const double dist = std::abs(cx - active_target_cx_);
            if (dist < best_dist) {
              best_dist = dist;
              live_cx = cx;
              live_cy = cy;
            }
          }
        }

        if (live_cx >= 0.0) {
          const double dt_seen = (now - active_target_last_seen_).seconds();
          if (dt_seen >= 0.015 && dt_seen <= 0.35) {
            const double inst_rate = std::clamp((live_cx - active_target_cx_) / dt_seen, -1.8, 1.8);
            active_target_cx_rate_ = 0.50 * active_target_cx_rate_ + 0.50 * inst_rate;
          }
          active_target_cx_ = live_cx;
          active_target_cy_ = std::max(active_target_cy_, live_cy);
          active_target_last_seen_ = now;
          const double err_center = live_cx - 0.50;
          if (live_cy >= 0.80 && std::abs(err_center) < 0.09) {
            // 目标数字已居中并到达画面底边：转入直行滚压阶段，让前后轴完整压过数字中心
            inlane_rollover_active_ = true;
            turning_cmd_.angular.z = 0.0;
            const auto roll_end = now + rclcpp::Duration::from_seconds(inlane_rollover_hold_);
            if (roll_end < turning_end_time_) {
              turning_end_time_ = roll_end;
              turn_cooldown_until_ = turning_end_time_ + rclcpp::Duration::from_seconds(turn_cooldown_);
            }
            cmd_pub_->publish(turning_cmd_);
            RCLCPP_INFO(
              get_logger(),
              "[digit rollover] centered at cx=%.2f cy=%.2f -> straight hold %.2fs",
              live_cx, live_cy, inlane_rollover_hold_);
            return;
          }
          const double pred_err = err_center + 0.12 * active_target_cx_rate_;
          const double eff_inlane_max =
            (inlane_max_yaw_rate_ > 0.0) ? std::min(max_yaw_rate_, inlane_max_yaw_rate_) : max_yaw_rate_;
          turning_cmd_.angular.z = std::clamp(
            turn_direction_sign_ * pred_err * inlane_yaw_gain_, -eff_inlane_max, eff_inlane_max);
          cmd_pub_->publish(turning_cmd_);
        } else if ((active_target_cy_ >= 0.76 && (now - active_target_last_seen_).seconds() >= 0.09) ||
                   (now - active_target_last_seen_).seconds() >= 0.18)
        {
          const double hold_sec = (active_target_cy_ >= 0.76)
            ? inlane_rollover_hold_
            : std::min(inlane_rollover_hold_, 0.55);
          inlane_rollover_active_ = true;
          turning_cmd_.angular.z = 0.0;
          const auto roll_end = now + rclcpp::Duration::from_seconds(hold_sec);
          if (roll_end < turning_end_time_) {
            turning_end_time_ = roll_end;
            turn_cooldown_until_ = turning_end_time_ + rclcpp::Duration::from_seconds(turn_cooldown_);
          }
          cmd_pub_->publish(turning_cmd_);
          RCLCPP_INFO(
            get_logger(),
            "[digit rollover] exited/lost (last cx=%.2f cy=%.2f) -> straight hold %.2fs",
            active_target_cx_, active_target_cy_, hold_sec);
        }
      }
      return;
    }
    if (now < turn_cooldown_until_) {
      publish_digit_slowdown(false, true);
      return;
    }

    const bool centroid_valid =
      (now - last_centroid_time_).seconds() <= centroid_timeout_;
    if (!centroid_valid) {
      publish_digit_slowdown(false, true);
      return;
    }

    // 清理超时轨迹
    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [&](const DigitTrack & tr) {
          return (now - tr.last_t).seconds() > track_timeout_;
        }),
      tracks_.end());

    const double frame_w = det_frame_width_ > 0 ? static_cast<double>(det_frame_width_) : 640.0;
    const double frame_h = det_frame_height_ > 0 ? static_cast<double>(det_frame_height_) : 480.0;

    // 空间最近邻关联：将本帧检测挂载到已有物理数字轨迹或新建轨迹
    bool any_digit_for_slowdown = false;
    std::vector<bool> track_used(tracks_.size(), false);
    for (const auto & target : msg->targets) {
      for (const auto & roi : target.rois) {
        if (roi.rect.width <= 0 || roi.rect.height <= 0) {
          continue;
        }
        const int digit = parse_digit_label(roi.type);
        if (digit < 0) {
          continue;
        }
        const double cx = std::clamp(
          (static_cast<double>(roi.rect.x_offset) + static_cast<double>(roi.rect.width) * 0.5) / frame_w,
          0.0, 1.0);
        const double cy = std::clamp(
          (static_cast<double>(roi.rect.y_offset) + static_cast<double>(roi.rect.height) * 0.5) / frame_h,
          0.0, 1.0);
        if (roi.confidence >= std::min(0.22, conf_threshold_) &&
            cy >= digit_slowdown_min_y_ && cy <= 0.92)
        {
          any_digit_for_slowdown = true;
        }
        if (roi.confidence < conf_threshold_) {
          continue;
        }
        if (cy < min_track_y_) {
          continue;
        }

        int best_ti = -1;
        double best_dist = 1e9;
        for (size_t ti = 0; ti < tracks_.size(); ++ti) {
          if (ti < track_used.size() && track_used[ti]) {
            continue;
          }
          const double dx = std::abs(cx - tracks_[ti].cx);
          const double dy = cy - tracks_[ti].cy;
          if (dx <= 0.13 && dy >= -0.05 && dy <= 0.16) {
            const double dist = std::hypot(dx, dy);
            if (dist < best_dist) {
              best_dist = dist;
              best_ti = static_cast<int>(ti);
            }
          }
        }

        if (best_ti >= 0) {
          auto & tr = tracks_[static_cast<size_t>(best_ti)];
          if (static_cast<size_t>(best_ti) < track_used.size()) {
            track_used[static_cast<size_t>(best_ti)] = true;
          }
          tr.cx = cx;
          tr.cy = cy;
          tr.last_t = now;
          tr.max_cy = std::max(tr.max_cy, cy);
          tr.obs.push_back(TrackObs{now, digit, static_cast<double>(roi.confidence), cx, cy});
          while (tr.obs.size() > static_cast<size_t>(obs_window_size_)) {
            tr.obs.pop_front();
          }
        } else {
          DigitTrack tr;
          tr.id = next_track_id_++;
          tr.cx = cx;
          tr.cy = cy;
          tr.first_cy = cy;
          tr.max_cy = cy;
          tr.first_t = now;
          tr.last_t = now;
          tr.obs.push_back(TrackObs{now, digit, static_cast<double>(roi.confidence), cx, cy});
          tracks_.push_back(std::move(tr));
        }
      }
    }
    publish_digit_slowdown(any_digit_for_slowdown);

    if (tracks_.empty()) {
      hold_active_ = false;
      return;
    }

    const double y_ref = std::clamp(last_centroid_norm_y_ + trigger_y_offset_, 0.20, 0.92);
    const double eff_y_tol = std::max(0.025, y_align_tolerance_);

    const double sec_since_yellow_now =
      has_yellow_resume_ ? (now - last_yellow_resume_time_).seconds() : 1e9;
    const bool allow_inlane_now =
      (inlane_min_sec_after_yellow_ <= 0.0) ||
      !has_yellow_resume_ ||
      (sec_since_yellow_now >= inlane_min_sec_after_yellow_);

    std::vector<TrackEval> ready;
    std::vector<ring_digit::Candidate> ring_candidates;
    std::vector<TrackEval> approaching_evals;
    std::vector<TrackEval> pair_early_candidates;
    std::vector<const DigitTrack *> unready_tracks;
    bool has_approaching_other = false;
    double max_ready_y = 0.0;
    bool any_border_urgent = false;

    const int min_obs_here = enable_ring_digit_pass_ ? std::min(frame_window_, 2) : frame_window_;
    for (const auto & tr : tracks_) {
      if (static_cast<int>(tr.obs.size()) < min_obs_here) {
        unready_tracks.push_back(&tr);
        continue;
      }
      const TrackEval ev = evaluate_track(
        tr, y_ref, eff_y_tol, cross_below_margin_, border_margin_x_, border_early_margin_,
        min_normal_dy_travel_, min_border_obs_, min_winner_conf_, zone_gold_cy_);
      if (ev.digit < 0) {
        unready_tracks.push_back(&tr);
        continue;
      }
      if (enable_ring_digit_pass_) {
        const double min_ring_dy =
          (has_yellow_resume_ && sec_since_yellow_now <= 1.2 && ev.cy >= 0.62) ? 0.0 : 0.012;
        if ((now - tr.last_t).seconds() <= 0.14 &&
          ev.cy >= 0.56 && ev.cy <= y_ref + cross_below_margin_ &&
          tr.first_cy <= y_ref + 0.08 && tr.max_cy - tr.first_cy >= min_ring_dy)
        {
          ring_candidates.push_back({
            ev.digit, ev.cx, ev.cy, ev.max_conf, ev.share, ev.confident_label_count,
            ev.label_count});
        }
        continue;
      }
      if (ev.crossed || ev.border_ready) {
        ready.push_back(ev);
        max_ready_y = std::max(max_ready_y, ev.cy);
        if (ev.border_ready) {
          any_border_urgent = true;
        }
      } else {
        unready_tracks.push_back(&tr);
        if (ev.approaching) {
          has_approaching_other = true;
          approaching_evals.push_back(ev);
        }
      }

      // 车道内并排双数字提前对中候选：非边缘目标、高共识 (>=4帧 & 占比>=0.70)、进入提前触发带
      if (((enable_inlane_centering_ && allow_inlane_now) || enable_pair_early_commit_) &&
          !ev.border_ready &&
          ev.label_count >= std::max(4, min_winner_count_) &&
          ev.share >= 0.70 &&
          ev.cy >= (y_ref - pair_early_margin_) &&
          ev.cy <= (y_ref + cross_below_margin_) &&
          tr.first_cy <= y_ref + 0.08 &&
          (!enable_pair_early_commit_ || (tr.max_cy - tr.first_cy) >= 0.015))
      {
        pair_early_candidates.push_back(ev);
      }
    }

    if (!enable_ring_digit_pass_ && !ready.empty() && !has_approaching_other) {
      for (const auto * utr : unready_tracks) {
        if (line_follower::is_counterpart_pending(
              *utr, ready, y_ref, cross_below_margin_, min_winner_conf_))
        {
          has_approaching_other = true;
          break;
        }
      }
    }

    if (enable_ring_digit_pass_) {
      const int index = ring_digit::choose(ring_candidates, y_ref);
      if (index >= 0 && ring_odom_fresh(now)) {
        const auto & winner = ring_candidates[static_cast<std::size_t>(index)];
        ring_pass_active_ = true;
        ring_selected_digit_ = winner.digit;
        ring_target_x_ = winner.cx;
        ring_target_y_ = winner.cy;
        ring_target_stamp_ = rclcpp::Time(msg->header.stamp);
        ring_last_seen_ = now;
        ring_deadline_ = now + rclcpp::Duration::from_seconds(3.4);
        ring_aligned_frames_ = 0;
        ring_target_rate_ = 0.0;
        ring_last_far_fwd_ = 0.24;
        set_ring_approach(winner.cx * 640.0, winner.cy * 480.0);
        clear_tracks();
        RCLCPP_INFO(get_logger(), "[ring digit selected] digit=%d cx=%.3f cy=%.3f",
          winner.digit, winner.cx, winner.cy);
      }
      return;
    }

    bool used_pair_early = false;
    if (ready.empty() && line_follower::is_pair_early_ready(pair_early_candidates)) {
      double max_cy = 0.0;
      for (const auto & ev : pair_early_candidates) {
        max_cy = std::max(max_cy, ev.cy);
      }
      ready = pair_early_candidates;
      max_ready_y = max_cy;
      has_approaching_other = false;
      used_pair_early = true;
    }

    if (ready.empty()) {
      hold_active_ = false;
      return;
    }

    // 双目标短时等待：若一侧数字先越线而另一侧轨迹紧随其后，短等最多 dual_track_hold_time_。
    if (has_approaching_other && !any_border_urgent && dual_track_hold_time_ > 0.0) {
      if (!hold_active_) {
        hold_active_ = true;
        hold_start_time_ = now;
      }
      if ((now - hold_start_time_).seconds() < dual_track_hold_time_ &&
          max_ready_y < (y_ref + 0.055))
      {
        return;
      }
    }

    // 防止边缘数字触发 border_ready 时单方面排除已并排接近的同高度数字（确保双数字同台比拼）
    if (!used_pair_early && !approaching_evals.empty()) {
      for (const auto & ev : approaching_evals) {
        if (std::abs(ev.cy - max_ready_y) <= 0.10) {
          ready.push_back(ev);
        }
      }
    }

    // 过滤低共识/低置信度噪声轨迹（防止单帧误检或反光抖动误触发转向）
    std::vector<TrackEval> credible;
    for (const auto & ev : ready) {
      if (ev.label_count >= min_winner_count_ && ev.share >= min_winner_share_ &&
          ev.max_conf >= min_winner_conf_)
      {
        credible.push_back(ev);
      } else if (ev.border_ready && ev.max_conf >= std::max(0.60, min_winner_conf_) &&
                 ev.share >= 0.55)
      {
        // 宽岔口边缘快速滑出目标允许高置信度放行
        credible.push_back(ev);
      }
    }
    if (credible.empty()) {
      return;
    }

    const auto winner = line_follower::pick_winning_track(credible);

    // 若胜出数字基本就在当前车头正前方（|x_diff| < eff_min_turn_x），不抢占巡线通道。
    const bool in_fork_split_now =
      (fork_split_max_sec_after_yellow_ > 0.0) &&
      has_yellow_resume_ &&
      (sec_since_yellow_now < fork_split_max_sec_after_yellow_);
    const double eff_min_turn_x =
      (in_fork_split_now && fork_right_min_yaw_ > 0.0) ? std::max(min_turn_x_diff_, 0.12) : min_turn_x_diff_;
    const double win_x_diff = line_follower::compute_digit_turn_x_diff(
      winner.cx, last_centroid_norm_x_, use_image_center_ref_);
    if (std::abs(win_x_diff) < eff_min_turn_x) {
      RCLCPP_INFO(
        get_logger(),
        "[digit skip] best:%d conf:%.2f share:%.2f |x_diff|=%.2f < %.2f (keep line follower)",
        winner.digit, winner.max_conf, winner.share, std::abs(win_x_diff), eff_min_turn_x);
      turn_cooldown_until_ = now + rclcpp::Duration::from_seconds(0.65);
      clear_tracks();
      return;
    }

    double winner_cx_rate = 0.0;
    double best_win_dist = 0.08;
    for (const auto & tr : tracks_) {
      const double d = std::hypot(tr.cx - winner.cx, tr.cy - winner.cy);
      if (d < best_win_dist && tr.obs.size() >= 2U) {
        const double dt_obs = (tr.obs.back().stamp - tr.obs.front().stamp).seconds();
        if (dt_obs >= 0.03) {
          winner_cx_rate = std::clamp((tr.obs.back().cx - tr.obs.front().cx) / dt_obs, -1.8, 1.8);
          best_win_dist = d;
        }
      }
    }

    trigger_turn(now, winner, y_ref, static_cast<int>(credible.size()), winner_cx_rate);
    clear_tracks();
  }

  void trigger_turn(
    const rclcpp::Time & now, const TrackEval & winner, double y_ref, int ready_count,
    double winner_cx_rate = 0.0)
  {
    publish_digit_slowdown(false, true);
    const double sec_since_yellow =
      has_yellow_resume_ ? (now - last_yellow_resume_time_).seconds() : 1e9;
    const bool allow_inlane =
      (inlane_min_sec_after_yellow_ <= 0.0) ||
      !has_yellow_resume_ ||
      (sec_since_yellow >= inlane_min_sec_after_yellow_);
    const bool in_fork_split_window =
      (fork_split_max_sec_after_yellow_ > 0.0) &&
      has_yellow_resume_ &&
      (sec_since_yellow < fork_split_max_sec_after_yellow_);

    const bool use_inlane_centering =
      enable_inlane_centering_ &&
      allow_inlane &&
      !winner.border_ready &&
      (ready_count >= 1) &&
      (std::abs(winner.cx - 0.50) <= 0.28);
    const double ref_x = (use_inlane_centering || use_image_center_ref_) ? 0.50 : last_centroid_norm_x_;
    const double eff_gain = use_inlane_centering ? inlane_yaw_gain_ : yaw_gain_;
    const double eff_lin = use_inlane_centering ? inlane_turn_linear_ : turn_linear_;
    const double eff_dur = use_inlane_centering ? inlane_turn_duration_ : turn_duration_;
    const double eff_max_yaw =
      (use_inlane_centering && inlane_max_yaw_rate_ > 0.0) ? std::min(max_yaw_rate_, inlane_max_yaw_rate_) : max_yaw_rate_;

    const double x_diff = winner.cx - ref_x;
    const double y_diff = winner.cy - y_ref;
    active_target_cx_rate_ = use_inlane_centering ? winner_cx_rate : 0.0;
    const double eff_x_diff = use_inlane_centering ? (x_diff + 0.12 * active_target_cx_rate_) : x_diff;
    double yaw = std::clamp(
      turn_direction_sign_ * eff_x_diff * eff_gain, -eff_max_yaw, eff_max_yaw);
    if (!use_inlane_centering && in_fork_split_window && fork_right_min_yaw_ > 0.0 &&
        yaw < 0.0 && x_diff >= 0.12)
    {
      yaw = std::clamp(std::min(yaw, -fork_right_min_yaw_), -max_yaw_rate_, max_yaw_rate_);
    }
    if (!use_inlane_centering && std::abs(yaw) < 1e-4) {
      return;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = eff_lin;
    cmd.angular.z = yaw;

    turning_cmd_ = cmd;
    turning_start_time_ = now;
    turning_end_time_ = now + rclcpp::Duration::from_seconds(eff_dur);
    turn_cooldown_until_ = turning_end_time_ + rclcpp::Duration::from_seconds(turn_cooldown_);
    turning_ = true;
    inlane_centering_active_ = use_inlane_centering;
    inlane_rollover_active_ = false;
    target_tracking_active_ = !use_inlane_centering && enable_turn_target_tracking_;
    target_tracking_centered_ = false;
    active_target_cx_ = winner.cx;
    active_target_cy_ = winner.cy;
    active_target_last_seen_ = now;
    active_turn_dir_ = (yaw >= 0.0) ? 1.0 : -1.0;
    active_initial_abs_yaw_ = std::abs(yaw);

    // 立即发布首帧转向指令，不等待下一个 50ms 定时器周期
    cmd_pub_->publish(turning_cmd_);

    RCLCPP_INFO(
      get_logger(),
      "[digit turn] best:%d conf:%.2f share:%.2f x_diff:%.2f y_diff:%.2f dur:%.2fs "
      "lin:%.2f ang:%.2f (tracks:%d%s)",
      winner.digit, winner.max_conf, winner.share, x_diff, y_diff, eff_dur,
      cmd.linear.x, cmd.angular.z, ready_count,
      use_inlane_centering ? ", inlane-center" :
      (in_fork_split_window ? ", fork-split" :
      ((winner.border_ready && !winner.crossed) ? ", border-early" : "")));
  }

  bool ring_odom_fresh(const rclcpp::Time & now) const
  {
    if (ring_odom_.empty()) {
      return false;
    }
    const double age = (now - ring_odom_.back().stamp).seconds();
    return age >= -0.02 && age <= 0.22;
  }

  void end_ring_pass(const char * reason)
  {
    if (!ring_pass_active_) {
      return;
    }
    RCLCPP_INFO(get_logger(), "[ring digit incomplete] digit=%d reason=%s",
      ring_selected_digit_, reason);
    ring_pass_active_ = false;
    ring_crossing_.reset();
    turn_cooldown_until_ = this->now() + rclcpp::Duration::from_seconds(0.40);
  }

  void set_ring_approach(double u, double v)
  {
    // In the surveyed homography, the car centerline is the locus h[0..2] * [u,v,1] = 0.
    const double center_u = -(ring_ground_.h[1] * v + ring_ground_.h[2]) / ring_ground_.h[0];
    const double error = (u - center_u) / 640.0;
    const double steer_error = v >= 0.60 * 480.0 ?
      ring_digit::damped_error(error, ring_target_rate_) : error;
    ring_cmd_.linear.x = ring_pass_speed_;
    ring_approach_raw_yaw_ = std::clamp(
      turn_direction_sign_ * steer_error * 4.5, -max_yaw_rate_, max_yaw_rate_);
    ring_cmd_.angular.z = line_follower::apply_digit_soft_edge_guard(
      ring_approach_raw_yaw_, last_centroid_norm_x_ - 0.50,
      ring_soft_edge_start_, ring_soft_edge_full_);
  }

  void update_ring_target(
    const ai_msgs::msg::PerceptionTargets & msg, const rclcpp::Time & now)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    if (ring_crossing_ || stamp <= ring_target_stamp_ || stamp.nanoseconds() <= 0 ||
      stamp > now + rclcpp::Duration::from_seconds(0.02) ||
      (now - stamp).seconds() > 0.22)
    {
      return;
    }
    double best = std::numeric_limits<double>::infinity();
    double runner_up = best;
    const ai_msgs::msg::Roi * match = nullptr;
    double u = 0.0;
    double v = 0.0;
    for (const auto & target : msg.targets) {
      for (const auto & roi : target.rois) {
        const auto & r = roi.rect;
        if (roi.confidence < conf_threshold_ || parse_digit_label(roi.type) < 0 ||
          r.width <= 0 || r.height <= 0 || r.x_offset < 4 || r.x_offset + r.width > 636)
        {
          continue;
        }
        const double x = r.x_offset + r.width * 0.5;
        const double y = r.y_offset + r.height * 0.5;
        const double error = ring_digit::pixel_match_error(
          x / 640.0, y / 480.0, ring_target_x_, ring_target_y_);
        if (error < best) {
          runner_up = best;
          best = error;
          match = &roi;
          u = x;
          v = y;
        } else {
          runner_up = std::min(runner_up, error);
        }
      }
    }
    if (!match || runner_up - best < 0.015) {
      ring_aligned_frames_ = 0;
      return;
    }

    // Association follows the locked physical marker even if the class prediction flickers.
    const double dt = (stamp - ring_target_stamp_).seconds();
    const double rate = (u / 640.0 - ring_target_x_) / dt;
    ring_target_rate_ = 0.55 * ring_target_rate_ + 0.45 * std::clamp(rate, -1.2, 1.2);
    ring_target_x_ = u / 640.0;
    ring_target_y_ = v / 480.0;
    ring_target_stamp_ = stamp;
    ring_last_seen_ = now;
    set_ring_approach(u, v);
    const auto center = ring_ground_.project(u, v);
    const auto far_edge = ring_ground_.project(u, match->rect.y_offset);
    if (far_edge) {
      ring_last_far_fwd_ = std::clamp(far_edge->forward, 0.14, 0.45);
    }
    if (!center || !far_edge || !ring_digit::ready_to_roll(v / 480.0, *center)) {
      ring_aligned_frames_ = 0;
      return;
    }
    const int req_frames = (v / 480.0 >= 0.76) ? 1 : 2;
    if (++ring_aligned_frames_ < req_frames) {
      return;
    }
    const auto pose = std::min_element(ring_odom_.begin(), ring_odom_.end(),
      [&stamp](const TimedOdom & a, const TimedOdom & b) {
        return std::abs((a.stamp - stamp).seconds()) < std::abs((b.stamp - stamp).seconds());
      });
    if (pose == ring_odom_.end() || std::abs((pose->stamp - stamp).seconds()) > 0.065) {
      return;
    }

    const double goal = far_edge->forward + ring_front_offset_ + ring_far_edge_padding_;
    ring_crossing_ = ring_digit::Clearance{pose->pose, goal, ring_rear_offset_};
    ring_roll_started_ = now;
    ring_roll_handed_off_ = false;
    ring_cmd_.angular.z = 0.0;
    RCLCPP_INFO(get_logger(), "[ring digit rolling] digit=%d rear_travel_m=%.3f",
      ring_selected_digit_, goal + ring_rear_offset_);
  }

  void tick_ring_pass(const rclcpp::Time & now)
  {
    if (now >= ring_deadline_ || !ring_odom_fresh(now)) {
      end_ring_pass(now >= ring_deadline_ ? "timeout" : "odom stale");
      return;
    }
    const double eff_edge_guard = ring_crossing_ ? std::max(inlane_edge_guard_, 0.30) : inlane_edge_guard_;
    const double eff_centroid_timeout = ring_crossing_ ? std::max(centroid_timeout_, 0.65) : centroid_timeout_;
    if (!ring_crossing_ || !ring_roll_handed_off_) {
      if ((now - last_centroid_time_).seconds() > eff_centroid_timeout) {
        end_ring_pass("centroid stale");
        return;
      }
      if (std::abs(last_centroid_norm_x_ - 0.50) > eff_edge_guard) {
        end_ring_pass("lane boundary");
        return;
      }
    }
    if (ring_crossing_) {
      const auto result = ring_crossing_->check(ring_odom_.back().pose);
      if (result == ring_digit::Crossing::off_course) {
        end_ring_pass("left crossing corridor");
        return;
      }
      if (result == ring_digit::Crossing::complete) {
        RCLCPP_INFO(get_logger(), "[ring digit complete] digit=%d rear crossed by odom",
          ring_selected_digit_);
        ring_pass_active_ = false;
        ring_crossing_.reset();
        turn_cooldown_until_ = now + rclcpp::Duration::from_seconds(turn_cooldown_);
        return;
      }
      if (ring_roll_handed_off_) {
        return;
      }
      const double lock_age = (now - ring_roll_started_).seconds();
      const double lock_dist = ring_crossing_->forward_progress(ring_odom_.back().pose);
      const bool dist_reached =
        (ring_roll_lock_dist_m_ > 0.0 && lock_dist >= ring_roll_lock_dist_m_);
      if (dist_reached || lock_age >= ring_roll_lock_sec_) {
        // Release the steering channel while continuing rear-axle verification.
        ring_roll_handed_off_ = true;
        RCLCPP_INFO(get_logger(),
          "[ring digit handoff] digit=%d lock=%.3fs dist=%.3fm; verifying odom",
          ring_selected_digit_, lock_age, lock_dist);
        return;
      }
    } else if ((now - ring_last_seen_).seconds() > (ring_target_y_ >= 0.76 ? 0.12 : 0.22)) {
      if (ring_target_y_ >= 0.70 && std::abs(ring_target_x_ - 0.50) <= 0.28) {
        const auto pose = std::min_element(ring_odom_.begin(), ring_odom_.end(),
          [&now](const TimedOdom & a, const TimedOdom & b) {
            return std::abs((a.stamp - now).seconds()) < std::abs((b.stamp - now).seconds());
          });
        if (pose != ring_odom_.end()) {
          const double goal =
            std::clamp(ring_last_far_fwd_, 0.14, 0.35) + ring_front_offset_ + ring_far_edge_padding_;
          ring_crossing_ = ring_digit::Clearance{pose->pose, goal, ring_rear_offset_};
          ring_roll_started_ = now;
          ring_roll_handed_off_ = false;
          ring_cmd_.linear.x = ring_pass_speed_;
          ring_cmd_.angular.z = 0.0;
          RCLCPP_INFO(get_logger(),
            "[ring digit rolling] digit=%d rear_travel_m=%.3f (bottom-exit fallback cx=%.2f cy=%.2f)",
            ring_selected_digit_, goal + ring_rear_offset_, ring_target_x_, ring_target_y_);
          if (!ring_crossing_) {
      ring_cmd_.angular.z = line_follower::apply_digit_soft_edge_guard(
        ring_approach_raw_yaw_, last_centroid_norm_x_ - 0.50,
        ring_soft_edge_start_, ring_soft_edge_full_);
    }
    cmd_pub_->publish(ring_cmd_);
          return;
        }
      }
      end_ring_pass("target lost before alignment");
      return;
    }
    if (!ring_crossing_) {
      ring_cmd_.angular.z = line_follower::apply_digit_soft_edge_guard(
        ring_approach_raw_yaw_, last_centroid_norm_x_ - 0.50,
        ring_soft_edge_start_, ring_soft_edge_full_);
    }
    cmd_pub_->publish(ring_cmd_);
  }

  void on_timer()
  {
    if (ring_pass_active_) {
      tick_ring_pass(this->now());
      return;
    }
    if (!turning_) {
      return;
    }
    if ((require_start_signal_ && !start_enabled_) || yellow_stopped_ ||
        this->now() >= turning_end_time_)
    {
      turning_ = false;
      inlane_centering_active_ = false;
      inlane_rollover_active_ = false;
      target_tracking_active_ = false;
      target_tracking_centered_ = false;
      active_target_cx_rate_ = 0.0;
      return;
    }
    if (inlane_centering_active_) {
      const double lane_offset = last_centroid_norm_x_ - 0.50;
      const bool near_edge_left = (turning_cmd_.angular.z > 0.05 && lane_offset > inlane_edge_guard_);
      const bool near_edge_right = (turning_cmd_.angular.z < -0.05 && lane_offset < -inlane_edge_guard_);
      if (near_edge_left || near_edge_right) {
        turning_cmd_.angular.z = 0.0;
        if (inlane_rollover_active_) {
          turning_ = false;
          inlane_centering_active_ = false;
          inlane_rollover_active_ = false;
          active_target_cx_rate_ = 0.0;
          return;
        }
      }
    }
    cmd_pub_->publish(turning_cmd_);
  }

  // Params
  std::string detection_topic_;
  std::string state_topic_;
  std::string start_topic_;
  std::string cmd_vel_topic_;
  std::string line_centroid_topic_;
  double conf_threshold_{kDefaultConfThreshold};
  int det_frame_width_{kDefaultDetFrameWidth};
  int det_frame_height_{kDefaultDetFrameHeight};
  int frame_window_{kDefaultFrameWindow};
  double turn_cooldown_{kDefaultTurnCooldown};
  double turn_duration_{kDefaultTurnDuration};
  double turn_linear_{kDefaultTurnLinear};
  double yaw_gain_{kDefaultYawGain};
  double max_yaw_rate_{kDefaultMaxYaw};
  double y_align_tolerance_{kDefaultYAlignTolerance};
  double turn_direction_sign_{kDefaultTurnDirectionSign};
  double centroid_timeout_{kDefaultCentroidTimeout};
  double track_timeout_{0.45};
  double dual_track_hold_time_{0.30};
  double border_margin_x_{0.16};
  double min_track_y_{0.45};
  int obs_window_size_{14};
  double zone_gold_cy_{0.62};
  double cross_below_margin_{0.14};
  double border_early_margin_{0.16};
  double min_winner_share_{0.50};
  int min_winner_count_{2};
  double min_winner_conf_{0.55};
  double min_normal_dy_travel_{0.02};
  int min_border_obs_{3};
  double min_turn_x_diff_{0.08};
  double trigger_y_offset_{0.0};
  bool enable_digit_centering_{true};
  bool use_image_center_ref_{false};
  bool enable_inlane_centering_{false};
  bool enable_pair_early_commit_{false};
  bool enable_turn_target_tracking_{false};
  double pair_early_margin_{0.070};
  double inlane_yaw_gain_{3.60};
  double inlane_max_yaw_rate_{0.0};
  double inlane_turn_linear_{0.22};
  double inlane_turn_duration_{1.75};
  double inlane_rollover_hold_{0.95};
  double inlane_edge_guard_{0.28};
  double inlane_min_sec_after_yellow_{0.0};
  double fork_split_max_sec_after_yellow_{0.0};
  double fork_right_min_yaw_{0.0};
  std::string digit_slowdown_topic_{"line_follower/digit_slowdown"};
  double digit_slowdown_min_y_{0.44};
  bool digit_slowdown_active_{false};
  rclcpp::Time digit_slowdown_hold_until_{0, 0, RCL_ROS_TIME};
  bool require_start_signal_{true};

  // State
  bool start_enabled_{false};
  bool yellow_stopped_{false};
  bool has_yellow_resume_{false};
  rclcpp::Time last_yellow_resume_time_{0, 0, RCL_ROS_TIME};
  bool turning_{false};
  bool inlane_centering_active_{false};
  bool inlane_rollover_active_{false};
  bool target_tracking_active_{false};
  bool target_tracking_centered_{false};
  double active_target_cx_{0.5};
  double active_target_cy_{0.5};
  double active_target_cx_rate_{0.0};
  rclcpp::Time active_target_last_seen_{0, 0, RCL_ROS_TIME};
  double active_turn_dir_{0.0};
  double active_initial_abs_yaw_{0.0};
  geometry_msgs::msg::Twist turning_cmd_;
  rclcpp::Time turning_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time turning_end_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time turn_cooldown_until_{0, 0, RCL_ROS_TIME};

  int next_track_id_{1};
  std::vector<DigitTrack> tracks_;
  bool hold_active_{false};
  rclcpp::Time hold_start_time_{0, 0, RCL_ROS_TIME};

  double last_centroid_norm_x_{0.5};
  double last_centroid_norm_y_{0.6458};
  rclcpp::Time last_centroid_time_{0, 0, RCL_ROS_TIME};

  bool enable_ring_digit_pass_{false};
  bool ring_seen_first_yellow_{false};
  ring_digit::GroundProjection ring_ground_{{}, 236.342, 438.130, 0.10, 0.65};
  double ring_front_offset_{0.155};
  double ring_rear_offset_{0.069657};
  double ring_far_edge_padding_{0.05};
  double ring_pass_speed_{0.22};
  double ring_roll_lock_sec_{0.30};
  double ring_roll_lock_dist_m_{0.0};
  double ring_soft_edge_start_{0.0};
  double ring_soft_edge_full_{0.0};
  double ring_approach_raw_yaw_{0.0};
  std::deque<TimedOdom> ring_odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ring_odom_sub_;
  bool ring_pass_active_{false};
  int ring_selected_digit_{0};
  int ring_aligned_frames_{0};
  double ring_target_x_{0.0};
  double ring_target_y_{0.0};
  double ring_target_rate_{0.0};
  double ring_last_far_fwd_{0.24};
  rclcpp::Time ring_last_detection_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time ring_target_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time ring_last_seen_{0, 0, RCL_ROS_TIME};
  rclcpp::Time ring_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time ring_roll_started_{0, 0, RCL_ROS_TIME};
  bool ring_roll_handed_off_{false};
  geometry_msgs::msg::Twist ring_cmd_;
  std::optional<ring_digit::Clearance> ring_crossing_;

  // ROS interfaces
  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr detection_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr centroid_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr digit_slowdown_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionTurnController>());
  rclcpp::shutdown();
  return 0;
}
