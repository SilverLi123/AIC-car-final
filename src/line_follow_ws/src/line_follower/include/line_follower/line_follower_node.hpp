#pragma once

#include <memory>
#include <optional>
#include <string>

#include <ai_msgs/msg/perception_targets.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "line_follower/dynamic_speed_planner.hpp"
#include "line_follower/finish_stop_controller.hpp"
#include "line_follower/fork_map_memory.hpp"
#include "line_follower/ground_cone_avoidance.hpp"
#include "line_follower/ground_cone_trajectory_planner.hpp"
#include "line_follower/ground_corridor_tracker.hpp"
#include "line_follower/line_lost_recovery.hpp"
#include "line_follower/red_digit_mask.hpp"
#include "line_follower/ring_map_memory.hpp"
#include "line_follower/track_map_memory.hpp"

namespace line_follower
{

enum class TrackState
{
  LOST = 0,
  TRACKING,
  YELLOW_LINE_DETECTED
};

struct ProcessingResult
{
  bool line_detected{false};
  bool yellow_line_detected{false};

  cv::Rect bounding_box{};
  cv::Point2f centroid{0.0F, 0.0F};
  // Steering-invariant vertical reference in ROI coordinates (decoupled from curve preview).
  double centroid_ref_y{0.0};

  double error{0.0};
  double near_error{0.0};
  double far_error{0.0};
  TrackState state{TrackState::LOST};

  cv::Mat roi_bgr;
  cv::Mat binary_mask;
  // Occlusion-bridged road mask (internal red obstacles bridged so road center never teleports).
  cv::Mat road_mask;
  // Raw un-eroded red mask of ROI for dual-path cone + hollow red-zone detection.
  cv::Mat red_mask_raw;

  bool near_road_valid{false};
  int near_road_left{0};
  int near_road_right{0};
  bool narrow_lane_visible{false};

  int roi_top{0};
  int roi_bottom{0};
  bool visual_finish_detected{false};
  double finish_black_cov{0.0};
  double finish_end_blue_ratio{0.0};
  int finish_end_blobs{0};
  int finish_end_transitions{0};
  FinishEndObservation finish_obs{};
};

class LineFollowerNode : public rclcpp::Node
{
public:
  LineFollowerNode();

private:
  void declare_parameters();
  void setup_interfaces();

  void start_callback(const std_msgs::msg::Bool::SharedPtr msg);
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void detection_cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void detection_targets_callback(const ai_msgs::msg::PerceptionTargets::SharedPtr msg);
  void digit_slowdown_callback(const std_msgs::msg::Bool::SharedPtr msg);
  void reverse_brake_timer_callback();
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg);

  std::optional<ProcessingResult> process_image(const cv::Mat & frame_bgr) const;

  bool detect_red(
    const cv::Mat & frame_bgr,
    const ProcessingResult & result,
    const cv::Point2d & line_centroid_roi,
    double & side_sign,
    cv::Point2d & red_centroid_img,
    cv::Point2d & div_base_img,
    cv::Point2d & div_target_img,
    double now_sec) const;

  std::string state_to_string(TrackState state) const;

  void publish_cmd_vel(
    double linear_speed,
    double yaw_rate,
    bool publish_stop,
    bool publish_avoid = false);

  void publish_state(TrackState state);
  void publish_centroid(double norm_x, double norm_y);

  void publish_debug_image(
    const sensor_msgs::msg::Image::ConstSharedPtr & source,
    const cv::Mat & frame_bgr,
    const ProcessingResult & result) const;

  static double clamp(double value, double min_value, double max_value);

  // ============================================================
  // Topics
  // ============================================================
  std::string image_topic_;
  std::string cmd_vel_topic_;
  std::string avoid_cmd_topic_{"/cmd_vel_avoid"};
  std::string detection_cmd_topic_{"/cmd_vel_detection"};
  std::string debug_image_topic_;
  std::string line_state_topic_;
  std::string start_topic_;
  std::string stop_cmd_topic_;
  std::string line_centroid_topic_;

  // ============================================================
  // Basic motion
  // ============================================================
  double target_speed_{0.6};
  double max_speed_{1.0};
  double min_speed_{0.0};
  double max_yaw_rate_{1.2};
  double kp_{1.8};
  double kd_{0.0};
  bool prev_err_valid_{false};
  double prev_error_{0.0};
  double filtered_d_err_{0.0};
  rclcpp::Time prev_err_time_;

  // ============================================================
  // ROI / image processing
  // ============================================================
  double roi_top_ratio_{0.5};
  double roi_bottom_ratio_{0.05};

  int gaussian_kernel_{5};
  double binary_threshold_{160.0};
  int morph_kernel_{5};
  int morph_iterations_{2};
  double min_contour_area_{2000.0};
  bool invert_binary_{false};

  cv::Mat morph_element_;

  // ============================================================
  // White road filter
  // ============================================================
  bool use_white_filter_{false};
  int white_h_low_{0};
  int white_h_high_{180};
  int white_s_max_{60};
  int white_v_min_{180};

  // ============================================================
  // Yellow line
  // ============================================================
  bool use_yellow_filter_{false};
  int yellow_h_low_{20};
  int yellow_h_high_{40};
  int yellow_s_min_{80};
  int yellow_v_min_{120};
  double yellow_area_ratio_threshold_{0.1};
  double yellow_stop_duration_{1.0};
  int yellow_permanent_count_{5};

  // 可选反向辅助制动；默认关闭。反向速度使用负值，脉冲由新鲜 Odom 截止。
  bool reverse_brake_enabled_{false};
  std::string odom_topic_{"/odom"};
  double reverse_speed_{0.0};
  double reverse_max_duration_{0.0};
  double reverse_cutoff_speed_{0.10};
  double reverse_abort_speed_{0.01};
  double reverse_odom_timeout_{0.15};
  bool reverse_brake_active_{false};
  bool odom_received_{false};
  double odom_linear_speed_{0.0};
  double odom_angular_z_{0.0};
  double odom_total_dist_m_{0.0};
  double odom_x_m_{0.0};
  double odom_y_m_{0.0};
  bool odom_yaw_initialized_{false};
  double odom_prev_raw_yaw_{0.0};
  double odom_unwrapped_yaw_rad_{0.0};
  rclcpp::Time odom_receive_time_;
  rclcpp::Time reverse_brake_start_time_;

  // 新增：同一条实体黄线只计数一次
  bool yellow_line_latched_{false};
  int yellow_clear_frames_{0};
  int yellow_clear_frames_required_{10};

  bool yellow_line_stop_active_{false};
  int yellow_line_detection_count_{0};
  double yellow_last_dist_m_{-10.0};
  bool yellow_last_dist_valid_{false};
  bool permanent_stop_{false};
  rclcpp::Time yellow_line_detection_time_;

  // Optional 2-layer visual finish-zone permanent stop:
  // Layer 1: horizontal closing black bar immediately behind yellow line
  // Layer 2: blue END zone with white letter blobs + stroke transitions immediately behind black bar
  bool enable_visual_finish_stop_{false};
  double finish_black_bar_min_cov_{0.52};
  double finish_end_blue_min_ratio_{0.45};
  int finish_end_min_blobs_{2};
  int finish_end_min_height_{12};
  int finish_end_min_transitions_{6};
  int finish_confirm_frames_{3};
  double finish_post_yellow_dist_{1.0};
  double finish_post_yellow_sec_{3.0};
  int visual_finish_pre_hits_{0};
  int visual_finish_confirm_frames_{0};
  bool visual_finish_window_active_{false};
  double visual_finish_window_start_dist_{0.0};
  rclcpp::Time visual_finish_window_start_time_;

  // ============================================================
  // Intersection probe
  // ============================================================
  bool enable_intersection_probe_{false};
  int intersection_band_height_{50};
  double intersection_dark_ratio_threshold_{0.9};
  double intersection_turn_speed_{0.2};
  double intersection_turn_yaw_rate_{0.8};
  double intersection_turn_duration_{1.0};
  double intersection_cooldown_{2.0};

  bool intersection_active_{false};
  rclcpp::Time intersection_end_time_;
  rclcpp::Time intersection_cooldown_until_;

  // ============================================================
  // Red obstacle avoidance
  // ============================================================
  bool enable_red_filter_{false};
  bool enable_red_digit_mask_{false};
  std::string red_digit_detection_topic_{"hobot_dnn_detection"};
  RedDigitMaskFilter red_digit_mask_filter_{};
  bool enable_blue_digit_bridge_{false};
  int red_h_low_1_{0};
  int red_h_high_1_{10};
  int red_h_low_2_{160};
  int red_h_high_2_{180};
  int red_s_min_{100};
  int red_v_min_{80};
  double red_area_ratio_threshold_{0.005};
  double red_turn_yaw_{0.6};
  double red_turn_linear_{0.0};
  double red_turn_duration_{1.0};
  int red_vote_frames_{8};
  double red_divider_angle_deg_{0.0};
  double red_divider_angle_rad_{0.0};

  int red_left_votes_{0};
  int red_right_votes_{0};
  int red_committed_dir_{0};
  double red_latch_cx_{0.5};
  bool red_latch_is_zone_{false};
  int red_clear_frames_{0};
  int red_latch_clear_frames_{5};
  bool red_turning_{false};
  double red_turn_yaw_cmd_{0.0};
  rclcpp::Time red_turn_end_time_;
  bool enable_red_predictive_speed_{false};
  double red_predictive_max_lat_accel_{0.42};

  // ============================================================
  // T-junction merge (fork map inner shortcut -> main road)
  // ============================================================
  bool enable_tjunction_merge_{false};
  int tjunction_merge_direction_{-1};
  int tjunction_arm_yellow_count_{2};
  double tjunction_min_arm_dist_{0.55};
  double tjunction_min_arm_time_{2.0};
  int tjunction_min_narrow_frames_{8};
  int tjunction_min_full_rows_{18};
  double tjunction_merge_speed_{0.13};
  double tjunction_merge_yaw_{1.35};
  double tjunction_min_duration_{0.85};
  double tjunction_max_duration_{2.35};
  double tjunction_top_dark_min_{0.75};
  double tjunction_upper_road_max_{0.42};
  double tjunction_exit_upper_road_min_{0.28};
  double tjunction_max_arm_dist_{0.0};
  int tjunction_confirm_frames_{1};
  bool tjunction_adaptive_handoff_{false};
  double tjunction_approach_speed_cap_{0.0};

  bool tjunction_armed_{false};
  bool tjunction_active_{false};
  bool tjunction_done_{false};
  double tjunction_arm_dist_m_{0.0};
  bool tjunction_start_yaw_valid_{false};
  double tjunction_start_yaw_rad_{0.0};
  rclcpp::Time tjunction_last_det_time_;
  rclcpp::Time tjunction_start_time_;
  int tjunction_narrow_frames_{0};
  int tjunction_wall_confirm_{0};
  int tjunction_armed_yellow_count_{-1};

  // ============================================================
  // Fork map memory (shadow verification / optional opt-in arming)
  // ============================================================
  bool enable_fork_map_memory_shadow_{false};
  bool enable_fork_map_memory_tmerge_arm_{false};
  std::string fork_map_state_topic_{"/fork_map_memory/state"};
  ForkMapMemory fork_map_memory_{};
  ForkSegment fork_map_last_logged_segment_{ForkSegment::UNKNOWN};
  ForkBranch fork_map_last_logged_branch_{ForkBranch::UNKNOWN};
  bool fork_map_last_arm_{false};
  double fork_map_last_log_dist_m_{-1.0};
  bool det_right_pulse_active_{false};
  rclcpp::Time det_right_pulse_until_;
  int det_turn_pulse_dir_{0};
  rclcpp::Time det_turn_pulse_until_;

  // ============================================================
  // Unified dual-map memory (Module #2: opt-in shared TrackMapSnapshot)
  // ============================================================
  bool enable_dual_map_memory_{false};
  std::string map_memory_type_{"auto"};
  bool dual_map_memory_shadow_only_{true};
  std::string dual_map_state_topic_{"/track_map_memory/state"};
  RingMapMemory ring_map_memory_{};
  TrackMapSnapshot active_track_map_snapshot_{};
  std::string dual_map_last_logged_seg_;
  std::string dual_map_last_logged_branch_;
  double dual_map_last_log_dist_m_{-1.0};

  // ============================================================
  // Multi-angle finish stop controller (Module #1: opt-in)
  // ============================================================
  bool enable_finish_stop_controller_{false};
  bool finish_stop_shadow_only_{false};
  std::string finish_stop_state_topic_{"/finish_stop/state"};
  FinishStopController finish_stop_controller_{};
  FinishStopState finish_stop_last_logged_state_{FinishStopState::IDLE};

  // ============================================================
  // Smart line-lost recovery (Module #4: opt-in)
  // ============================================================
  bool enable_smart_line_lost_recovery_{false};
  std::string smart_lost_state_topic_{"/line_lost_recovery/state"};
  LineLostRecovery line_lost_recovery_{};
  LineLostPhase line_lost_last_logged_phase_{LineLostPhase::TRACKING};

  // ============================================================
  // Global dynamic speed planner (Module #3: opt-in)
  // ============================================================
  bool enable_dynamic_speed_planner_{false};
  std::string speed_planner_state_topic_{"/dynamic_speed_planner/state"};
  DynamicSpeedPlanner dynamic_speed_planner_{};
  SpeedLimiterTag speed_planner_last_logged_tag_{SpeedLimiterTag::CRUISE};
  rclcpp::Time speed_planner_last_log_time_;

  // ============================================================
  // Ground-plane homography swept-clearance red cone avoidance
  // ============================================================
  bool enable_ground_cone_avoidance_{false};
  bool ground_cone_shadow_only_{true};
  std::string ground_cone_calibration_file_;
  std::string ground_cone_state_topic_{"/ground_cone_avoidance/state"};
  GroundConeAvoidance ground_cone_avoidance_{};
  GroundConePhase ground_cone_last_logged_phase_{GroundConePhase::IDLE};
  rclcpp::Time ground_cone_last_log_time_;

  // ============================================================
  // Multi-slice Ackermann cone trajectory planner (opt-in, default false)
  // ============================================================
  bool enable_ground_cone_traj_planner_{false};
  bool ground_cone_traj_shadow_only_{true};
  std::string ground_cone_traj_state_topic_{"/ground_cone_traj/state"};
  GroundCorridorTracker ground_corridor_tracker_{};
  GroundConeTrajectoryPlanner ground_cone_traj_planner_{};
  ConeTrajPhase ground_cone_traj_last_phase_{ConeTrajPhase::IDLE};
  rclcpp::Time ground_cone_traj_last_log_time_;

  bool last_red_overlay_valid_{false};
  cv::Point2d last_red_center_img_{0.0, 0.0};
  cv::Point2d last_div_base_img_{0.0, 0.0};
  cv::Point2d last_div_target_img_{0.0, 0.0};

  // ============================================================
  // Line state / runtime state
  // ============================================================
  double line_lost_stop_time_{0.8};
  double speed_gain_damping_{0.5};
  bool publish_debug_image_{true};

  // Approach-digit slowdown (cooperative with detection_turn_controller)
  std::string digit_slowdown_topic_{"line_follower/digit_slowdown"};
  double digit_approach_speed_cap_{0.0};
  double digit_slowdown_timeout_{0.25};
  bool digit_slowdown_active_{false};
  rclcpp::Time digit_slowdown_time_;

  // Curve-preview slew state
  bool curve_preview_yaw_initialized_{false};
  double curve_preview_last_yaw_rate_{0.0};
  rclcpp::Time curve_preview_last_time_;

  // Opt-in post-yellow curve profile (e.g. Fork post-Y3 big hairpin + final right bend only)
  bool enable_post_yellow_curve_profile_{false};
  int post_yellow_curve_start_count_{3};
  double post_yellow_curve_kp_{3.45};
  double post_yellow_sharp_curve_threshold_{0.26};
  double post_yellow_sharp_curve_speed_{0.10};
  double post_yellow_base_far_weight_{0.24};
  double post_yellow_max_far_weight_{0.48};
  bool post_yellow_curve_logged_{false};

  // OPT1/OPT4 red-avoidance slew & release hold state
  bool red_slew_initialized_{false};
  double red_slew_last_yaw_{0.0};
  rclcpp::Time red_slew_last_time_;
  bool red_last_active_valid_{false};
  bool red_last_was_zone_or_line_{false};
  rclcpp::Time red_last_active_time_;

  bool start_enabled_{false};
  bool pause_time_valid_{false};
  rclcpp::Time pause_start_time_;
  TrackState last_state_{TrackState::LOST};
  rclcpp::Time last_detection_time_;

  // ============================================================
  // ROS interfaces
  // ============================================================
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr avoid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fork_map_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr dual_map_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr finish_stop_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr line_lost_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr speed_planner_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ground_cone_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ground_cone_traj_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr centroid_pub_;

  image_transport::Subscriber image_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr det_cmd_sub_;
  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr detection_targets_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr digit_slowdown_sub_;
  rclcpp::TimerBase::SharedPtr reverse_brake_timer_;

  image_transport::Publisher debug_pub_;
  bool debug_enabled_{false};
};

}  // namespace line_follower
