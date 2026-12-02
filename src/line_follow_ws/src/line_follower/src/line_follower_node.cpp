#include "line_follower/line_follower_node.hpp"
#include "line_follower/passable_gap_guidance.hpp"
#include "line_follower/red_lat_accel_limiter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/point.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/bool.hpp>

namespace
{

struct CurveAssistRuntime
{
  bool reverse_curve_active{false};
  int reverse_confirm_count{0};
  int reverse_clear_count{0};
  bool near_valid{false};
  bool far_valid{false};
  double near_error{0.0};
  double far_error{0.0};
  double curve_level{0.0};
  bool speed_slew_initialized{false};
  double last_speed_cmd{0.0};
  rclcpp::Time last_speed_time{0, 0, RCL_ROS_TIME};
};

CurveAssistRuntime g_curve_assist;

// 红色目标运行时信息。
// 放在 cpp 内部，避免为了这一版修改 line_follower_node.hpp。
struct RedAvoidRuntime
{
  bool valid{false};

  // 横向红色停车线 / 镂空红色禁行区 / 红锥统一进入避障，按最近威胁（bottom_ratio）排序。
  bool red_line_detected{false};
  bool is_red_line{false};
  bool is_red_zone{false};
  cv::Rect red_line_bbox_img{};

  // 当前选中的最近威胁红色目标。
  cv::Rect bbox_img{};
  cv::Point2d center_img{};
  cv::Point2d bottom_img{};

  double aspect_ratio{0.0};
  double contour_area_ratio{0.0};
  double bottom_ratio{0.0};
  double effective_near_ratio{0.38};

  bool in_corridor{false};
  bool still_blocking{false};
  double risk{0.0};
  bool very_close{false};

  double gap_left_l{0.0};
  double gap_left_r{0.0};
  double w_left_px{0.0};
  double gap_right_l{0.0};
  double gap_right_r{0.0};
  double w_right_px{0.0};
  bool dead_end_decided{false};
  int dead_end_dir{0};

  bool road_edges_valid{false};
  double road_left_u{0.0};
  double road_right_u{0.0};
  bool road_left_bounded{false};
  bool road_right_bounded{false};
  double cone_base_left_u{0.0};
  double cone_base_right_u{0.0};
  std::array<line_follower::ConeObservation, 3> multi_cones{};
  size_t num_multi_cones{0U};
};

RedAvoidRuntime g_red_avoid;

// 运行过程中短暂丢线时，保持一个低速前进和上一帧转向，
// 避免除黄色停车线之外的情况把车停住。
struct MotionRuntime
{
  bool valid{false};
  double last_linear{0.08};
  double last_yaw{0.0};
};

MotionRuntime g_motion;

}  // namespace

namespace line_follower
{

LineFollowerNode::LineFollowerNode()
: Node("line_follower_node")
{
  declare_parameters();
  setup_interfaces();

  const int kernel_size = std::max<int>(1, morph_kernel_);
  morph_element_ = cv::getStructuringElement(
    cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
  last_detection_time_ = this->now();
  yellow_line_detection_time_ = this->now();
  digit_slowdown_time_ = this->now();
  speed_planner_last_log_time_ = this->now();
  det_turn_pulse_until_ = this->now();
  det_right_pulse_until_ = this->now();
  last_state_ = TrackState::LOST;
  yellow_line_stop_active_ = false;
  yellow_line_detection_count_ = 0;
  yellow_line_latched_ = false;
  yellow_clear_frames_ = 0;
  permanent_stop_ = false;
  visual_finish_pre_hits_ = 0;
  visual_finish_confirm_frames_ = 0;
  visual_finish_window_active_ = false;
  visual_finish_window_start_dist_ = 0.0;
  visual_finish_window_start_time_ = this->now();
  start_enabled_ = false;
  red_left_votes_ = 0;
  red_right_votes_ = 0;
  red_committed_dir_ = 0;
  red_clear_frames_ = 0;
  red_turning_ = false;
  red_turn_end_time_ = this->now();
  last_red_overlay_valid_ = false;
  prev_err_valid_ = false;
  prev_error_ = 0.0;
  filtered_d_err_ = 0.0;
  prev_err_time_ = this->now();
  odom_total_dist_m_ = 0.0;
  tjunction_armed_ = false;
  tjunction_active_ = false;
  tjunction_done_ = false;
  tjunction_arm_dist_m_ = 0.0;
  tjunction_last_det_time_ = this->now();
  tjunction_start_time_ = this->now();
  red_slew_initialized_ = false;
  red_slew_last_yaw_ = 0.0;
  red_slew_last_time_ = this->now();
  red_last_active_valid_ = false;
  red_last_was_zone_or_line_ = false;
  red_last_active_time_ = this->now();
  tjunction_narrow_frames_ = 0;
  tjunction_wall_confirm_ = 0;
  tjunction_armed_yellow_count_ = -1;
  yellow_last_dist_valid_ = false;

  RCLCPP_INFO(
    this->get_logger(),
    "Line follower subscribing to '%s', publishing cmd_vel on '%s', start_topic: '%s'",
    image_topic_.c_str(), cmd_vel_topic_.c_str(), start_topic_.c_str());

  RCLCPP_INFO(
    this->get_logger(),
    "System features: kp=%.2f, kd=%.3f, avoid_topic='%s', det_cmd='%s', "
    "red_zone_cluster=%s, passable_gap=%s, tjunction_merge=%s",
    kp_, kd_, avoid_cmd_topic_.c_str(), detection_cmd_topic_.c_str(),
    this->get_parameter("enable_red_zone_cluster").as_bool() ? "on" : "off",
    this->get_parameter("enable_passable_gap_red_avoid").as_bool() ? "on" : "off",
    enable_tjunction_merge_ ? "on" : "off");

  if (this->get_parameter("enable_curve_preview_steering").as_bool()) {
    RCLCPP_WARN(
      this->get_logger(),
      "Fork curve-preview steering enabled: max_far_weight=%.2f, yaw_slew=%.2f rad/s",
      this->get_parameter("curve_preview_max_far_weight").as_double(),
      this->get_parameter("curve_preview_yaw_slew_rate").as_double());
  }
}

void LineFollowerNode::declare_parameters()
{
  this->declare_parameter("image_topic", "/ascamera/camera_publisher/rgb/image0");
  this->declare_parameter("cmd_vel_topic", "/cmd_vel");
  this->declare_parameter("avoid_cmd_topic", "/cmd_vel_avoid");
  this->declare_parameter("detection_cmd_topic", "/cmd_vel_detection");
  this->declare_parameter("debug_image_topic", "line_follower/debug_image");
  this->declare_parameter("line_state_topic", "line_follower/track_state");
  this->declare_parameter("start_topic", "line_follower/start_cmd");
  this->declare_parameter("stop_cmd_topic", "/cmd_vel_stop");
  this->declare_parameter("line_centroid_topic", "line_follower/centroid");

  this->declare_parameter("target_speed", 0.6);
  this->declare_parameter("max_speed", 1.0);
  this->declare_parameter("min_speed", 0.0);
  this->declare_parameter("max_yaw_rate", 1.2);
  this->declare_parameter("kp", 1.8);
  this->declare_parameter("kd", 0.0);

  this->declare_parameter("roi_top_ratio", 0.5);
  this->declare_parameter("roi_bottom_ratio", 0.05);
  this->declare_parameter("gaussian_kernel", 5);
  this->declare_parameter("binary_threshold", 160.0);
  this->declare_parameter("morph_kernel", 5);
  this->declare_parameter("morph_iterations", 2);
  this->declare_parameter("min_contour_area", 2000.0);
  this->declare_parameter("invert_binary", false);
  this->declare_parameter("use_white_filter", false);
  this->declare_parameter("white_h_low", 0);
  this->declare_parameter("white_h_high", 180);
  this->declare_parameter("white_s_max", 60);
  this->declare_parameter("white_v_min", 180);

  this->declare_parameter("use_yellow_filter", false);
  this->declare_parameter("yellow_h_low", 20);
  this->declare_parameter("yellow_h_high", 40);
  this->declare_parameter("yellow_s_min", 80);
  this->declare_parameter("yellow_v_min", 120);
  this->declare_parameter("yellow_area_ratio_threshold", 0.1);
  this->declare_parameter("yellow_stop_duration", 1.0);
  this->declare_parameter("yellow_permanent_count", 5);
  this->declare_parameter("yellow_clear_frames", 10);
  this->declare_parameter("enable_visual_finish_stop", true);
  this->declare_parameter("finish_black_bar_min_cov", 0.52);
  this->declare_parameter("finish_end_blue_min_ratio", 0.45);
  this->declare_parameter("finish_end_min_blobs", 2);
  this->declare_parameter("finish_end_min_height", 12);
  this->declare_parameter("finish_end_min_transitions", 6);
  this->declare_parameter("finish_confirm_frames", 3);
  this->declare_parameter("finish_post_yellow_dist", 1.0);
  this->declare_parameter("finish_post_yellow_sec", 3.0);

  // 完整多角度终点停车状态机（模块1：默认关闭，零侵入）
  this->declare_parameter("enable_finish_stop_controller", false);
  this->declare_parameter("finish_stop_shadow_only", false);
  this->declare_parameter("finish_stop_arm_likelihood", 0.40);
  this->declare_parameter("finish_stop_approach_speed_cap", 0.34);
  this->declare_parameter("finish_stop_brake_decel", 1.60);
  this->declare_parameter("finish_stop_margin_m", 0.06);
  this->declare_parameter("finish_stop_settled_sec", 0.25);
  this->declare_parameter("finish_stop_state_topic", "/finish_stop/state");
  this->declare_parameter("enable_smart_line_lost_recovery", false);
  this->declare_parameter("smart_lost_recovery_speed", 0.22);
  this->declare_parameter("smart_lost_search_speed", 0.18);
  this->declare_parameter("smart_lost_max_dist_m", 0.70);
  this->declare_parameter("smart_lost_max_yaw_deg", 75.0);
  this->declare_parameter("smart_lost_max_time_sec", 2.20);
  this->declare_parameter("smart_lost_state_topic", "/line_lost_recovery/state");
  this->declare_parameter("enable_dynamic_speed_planner", false);
  this->declare_parameter("speed_planner_cruise_speed", 0.72);
  this->declare_parameter("speed_planner_max_lat_accel", 0.42);
  this->declare_parameter("speed_planner_plan_decel", 1.35);
  this->declare_parameter("speed_planner_max_accel", 1.25);
  this->declare_parameter("speed_planner_exit_boost_accel", 1.65);
  this->declare_parameter("speed_planner_brake_margin_m", 0.12);
  this->declare_parameter("speed_planner_state_topic", "/dynamic_speed_planner/state");
  this->declare_parameter("enable_reverse_brake", false);
  this->declare_parameter("odom_topic", "/odom");
  this->declare_parameter("reverse_speed", 0.0);
  this->declare_parameter("reverse_max_duration", 0.0);
  this->declare_parameter("reverse_cutoff_speed", 0.10);
  this->declare_parameter("reverse_abort_speed", 0.01);
  this->declare_parameter("reverse_odom_timeout", 0.15);
  this->declare_parameter("enable_intersection_probe", false);
  this->declare_parameter("intersection_band_height", 50);
  this->declare_parameter("intersection_dark_ratio_threshold", 0.9);
  this->declare_parameter("intersection_turn_speed", 0.2);
  this->declare_parameter("intersection_turn_yaw_rate", 0.8);
  this->declare_parameter("intersection_turn_duration", 1.0);
  this->declare_parameter("intersection_cooldown", 2.0);
  // 红色避障
  this->declare_parameter("enable_red_filter", false);
  this->declare_parameter("enable_red_digit_mask", false);
  this->declare_parameter("red_digit_detection_topic", "hobot_dnn_detection");
  this->declare_parameter("red_digit_mask_min_conf", 0.30);
  this->declare_parameter("red_digit_mask_timeout_sec", 0.30);
  this->declare_parameter("red_digit_mask_pad_px", 12);
  this->declare_parameter("red_digit_mask_pad_bottom_px", 28);
  this->declare_parameter("enable_blue_digit_bridge", false);
  this->declare_parameter("red_h_low_1", 0);
  this->declare_parameter("red_h_high_1", 10);
  this->declare_parameter("red_h_low_2", 160);
  this->declare_parameter("red_h_high_2", 180);
  this->declare_parameter("red_s_min", 100);
  this->declare_parameter("red_v_min", 80);
  this->declare_parameter("red_area_ratio_threshold", 0.005);
  this->declare_parameter("red_turn_yaw", 0.6);
  this->declare_parameter("red_turn_linear", 0.0);
  this->declare_parameter("red_turn_duration", 1.0);
  this->declare_parameter("red_vote_frames", 8);
  this->declare_parameter("red_divider_angle_deg", 0.0);

  // 连续弯辅助：默认关闭，关闭时完全沿用原 70% near + 30% far 逻辑。
  this->declare_parameter("base_far_weight", 0.30);
  this->declare_parameter("enable_continuous_curve_assist", false);
  this->declare_parameter("reverse_curve_min_error", 0.12);
  this->declare_parameter("reverse_curve_threshold", 0.35);
  this->declare_parameter("reverse_curve_confirm_frames", 3);
  this->declare_parameter("reverse_curve_clear_frames", 4);
  this->declare_parameter("reverse_curve_speed", 0.16);
  this->declare_parameter("sharp_curve_threshold", 0.50);
  this->declare_parameter("sharp_curve_speed", 0.20);
  this->declare_parameter("enable_smooth_curve_speed", false);
  this->declare_parameter("curve_speed_slew_rate", 1.6);
  // 岔路实验专用转向预瞄；默认关闭，未设置时保留旧控制行为。
  this->declare_parameter("enable_curve_preview_steering", false);
  this->declare_parameter("curve_preview_max_far_weight", 0.45);
  this->declare_parameter("curve_preview_yaw_slew_rate", 8.0);
  // 可选后段急弯专用参数（例如岔路黄线 3 后的大 U 弯 + 终点前右弯）；默认关闭。
  this->declare_parameter("enable_post_yellow_curve_profile", false);
  this->declare_parameter("post_yellow_curve_start_count", 3);
  this->declare_parameter("post_yellow_curve_kp", 3.45);
  this->declare_parameter("post_yellow_sharp_curve_threshold", 0.26);
  this->declare_parameter("post_yellow_sharp_curve_speed", 0.10);
  this->declare_parameter("post_yellow_base_far_weight", 0.24);
  this->declare_parameter("post_yellow_max_far_weight", 0.48);

  // 柔性红锥避让：默认关闭，关闭时保留原固定时间 red_turning_ 控制。
  this->declare_parameter("enable_soft_red_avoidance", false);
  this->declare_parameter("red_soft_yaw", 0.30);
  this->declare_parameter("red_near_ratio", 0.35);
  // 红色目标非常靠近时，即使道路走廊判断有偏差，也强制允许避让。
  this->declare_parameter("red_very_close_ratio", 0.72);
  this->declare_parameter("red_corridor_half_width_ratio", 0.42);
  this->declare_parameter("red_soft_speed", 0.15);
  this->declare_parameter("red_soft_curve_yaw_limit", 0.15);

  // 红色目标分类与连续弯防碰撞参数。
  // 横向红线：宽高比很大且横跨画面较宽时，不作为红锥进入 soft avoidance。
  this->declare_parameter("red_line_aspect_ratio_min", 3.0);
  this->declare_parameter("red_line_min_width_ratio", 0.30);

  // 小红锥按“单个有效轮廓面积 / ROI 面积”判断，不能再把所有红色噪点面积相加。
  this->declare_parameter("red_cone_area_ratio_threshold", 0.0006);
  this->declare_parameter("red_cone_min_bbox_width", 4);
  this->declare_parameter("red_cone_min_bbox_height", 4);

  // 动态斥力：risk=0 时为 red_soft_yaw，risk=1 时放大到
  // red_soft_yaw * (1 + red_repulsion_gain)。
  this->declare_parameter("red_repulsion_gain", 1.5);

  // 当巡线正在朝红锥一侧转时，最多削弱到该比例，不能把弯道转向完全清零。
  this->declare_parameter("red_lane_keep_min_factor", 0.40);

  // 白道边界护栏：当车体已偏向避让侧（快压对侧黑线）时，平滑衰减红障斥力并恢复巡线回中力。
  this->declare_parameter("red_edge_guard_start_error", 0.25);
  this->declare_parameter("red_edge_guard_full_error", 0.50);
  this->declare_parameter("red_edge_guard_min_repulsion", 0.25);

  // 镂空红色禁行区（24x13cm 细红条纹）聚类检测与方向锁存参数
  this->declare_parameter("enable_red_zone_cluster", true);
  this->declare_parameter("red_zone_min_width_ratio", 0.10);
  this->declare_parameter("red_zone_min_pixels", 120);
  this->declare_parameter("red_zone_near_ratio", 0.26);
  this->declare_parameter("red_zone_soft_yaw", 0.24);
  this->declare_parameter("red_latch_clear_frames", 5);
  // Fork-map passable-gap avoidance mode (false preserves Ring OPT1/3/4 behavior)
  this->declare_parameter("enable_passable_gap_red_avoid", false);
  // Optional Fork passable-gap cone margin/release tuning (defaults preserve YOLO_FORK_BASE verbatim)
  this->declare_parameter("passable_gap_cone_margin_ratio", 0.23);
  this->declare_parameter("passable_gap_cone_clear_margin", 0.10);
  // Ring OPT1/3/4 parameters (all inert by default when unset/disabled)
  this->declare_parameter("red_enable_intrusion_scaling", false);
  this->declare_parameter("red_cone_clear_margin", 0.22);
  this->declare_parameter("red_zone_clear_margin", 0.16);
  this->declare_parameter("red_intrusion_full_ratio", 0.48);
  this->declare_parameter("red_zone_return_yaw_limit", 9.9);
  this->declare_parameter("red_cone_return_yaw_limit", 9.9);
  this->declare_parameter("red_cone_close_no_return_ratio", 1.0);
  this->declare_parameter("red_close_suppress_excess_edge", false);
  this->declare_parameter("red_avoid_yaw_slew_rate", 0.0);
  this->declare_parameter("red_avoid_release_hold_sec", 0.35);
  this->declare_parameter("red_roi_top_ratio", -1.0);
  this->declare_parameter("red_avoid_max_yaw_rate", 9.9);
  this->declare_parameter("red_cone_max_curvature", 0.0);
  this->declare_parameter("red_cone_entry_speed", 0.0);
  this->declare_parameter("red_avoid_max_lat_accel", 0.0);
  this->declare_parameter("red_avoid_highspeed_slew_ref_speed", 0.0);
  this->declare_parameter("enable_red_predictive_speed", false);
  this->declare_parameter("red_predictive_max_lat_accel", 0.42);

  // 岔路内支路 ┤ 丁字路口安全并线（默认关闭，仅在岔路图配置开启）
  this->declare_parameter("enable_tjunction_merge", false);
  this->declare_parameter("tjunction_merge_direction", -1);
  this->declare_parameter("tjunction_arm_yellow_count", 2);
  this->declare_parameter("tjunction_min_arm_dist", 0.55);
  this->declare_parameter("tjunction_min_arm_time", 2.0);
  this->declare_parameter("tjunction_min_narrow_frames", 8);
  this->declare_parameter("tjunction_min_full_rows", 18);
  this->declare_parameter("tjunction_merge_speed", 0.13);
  this->declare_parameter("tjunction_merge_yaw", 1.35);
  this->declare_parameter("tjunction_min_duration", 0.85);
  this->declare_parameter("tjunction_max_duration", 2.35);
  this->declare_parameter("tjunction_top_dark_min", 0.75);
  this->declare_parameter("tjunction_upper_road_max", 0.42);
  this->declare_parameter("tjunction_exit_upper_road_min", 0.28);
  this->declare_parameter("tjunction_max_arm_dist", 0.0);
  this->declare_parameter("tjunction_confirm_frames", 1);
  this->declare_parameter("tjunction_adaptive_handoff", false);
  this->declare_parameter("tjunction_approach_speed_cap", 0.0);

  // 岔路轻量地图记忆（默认关闭；先以 Shadow 观测模式验证，不改动控制权）
  this->declare_parameter("enable_fork_map_memory_shadow", false);
  this->declare_parameter("enable_fork_map_memory_tmerge_arm", false);
  this->declare_parameter("fork_map_state_topic", "/fork_map_memory/state");

  // 双地图统一记忆系统（模块2：默认关闭，零侵入；Ring/Fork 共用定位接口）
  this->declare_parameter("enable_dual_map_memory", false);
  this->declare_parameter("map_memory_type", "auto");
  this->declare_parameter("dual_map_memory_shadow_only", true);
  this->declare_parameter("dual_map_state_topic", "/track_map_memory/state");

  // 地面单应矩阵 + 扫掠走廊红锥避让（默认关闭；Ring/Fork 通用）
  this->declare_parameter("enable_ground_cone_avoidance", false);
  this->declare_parameter("ground_cone_shadow_only", true);
  this->declare_parameter("ground_cone_calibration_file", "");
  this->declare_parameter("ground_cone_state_topic", "/ground_cone_avoidance/state");
  this->declare_parameter("ground_cone_vehicle_half_width", 0.095);
  this->declare_parameter("ground_cone_front_overhang", 0.155);
  this->declare_parameter("ground_cone_rear_overhang", 0.120);
  this->declare_parameter("ground_cone_safety_margin", 0.015);
  this->declare_parameter("ground_cone_rear_clear_margin", 0.020);
  this->declare_parameter("ground_cone_max_lat_accel", 0.38);
  this->declare_parameter("ground_cone_recovery_sec", 0.25);
  this->declare_parameter("ground_cone_max_pass_speed", 0.54);
  this->declare_parameter("ground_cone_tight_gap_speed", 0.26);
  this->declare_parameter("ground_cone_min_pass_speed", 0.22);
  this->declare_parameter("ground_cone_lock_dist", 0.46);
  this->declare_parameter("ground_cone_preview_override", true);

  // 多截面道路走廊 + 阿克曼整车轨迹规划避锥（可选开关，默认关闭）
  this->declare_parameter("enable_ground_cone_traj_planner", false);
  this->declare_parameter("ground_cone_traj_shadow_only", true);
  this->declare_parameter("ground_cone_traj_state_topic", "/ground_cone_traj/state");
  this->declare_parameter("ground_cone_traj_min_cone_clear", 0.020);
  this->declare_parameter("ground_cone_traj_min_border_clear", 0.008);
  this->declare_parameter("ground_cone_traj_latency_sec", 0.08);
  this->declare_parameter("ground_cone_traj_wheelbase", 0.145);
  this->declare_parameter("ground_cone_traj_max_lat_accel", 0.40);
  this->declare_parameter("ground_cone_traj_min_speed", 0.18);
  this->declare_parameter("ground_cone_traj_blocked_confirm_frames", 4);

  // 红色避障只允许减速，不允许停车。无论红线还是红锥，最低保持该前进速度。
  this->declare_parameter("red_min_forward_speed", 0.06);

  // 红色停车线也需要绕行。若左右可用空间近似相同，使用该固定避让方向：
  // -1 = 向右绕，+1 = 向左绕。
  this->declare_parameter("red_line_fallback_direction", -1);
  this->declare_parameter("red_line_soft_yaw", 0.35);
  this->declare_parameter("red_line_speed", 0.12);

  // 丢线不停车：超过 line_lost_stop_time 只切换 LOST 状态，仍低速前进。
  this->declare_parameter("line_lost_stop_time", 0.8);
  this->declare_parameter("line_lost_forward_speed", 0.06);
  this->declare_parameter("line_lost_yaw_hold_factor", 0.85);
  this->declare_parameter("speed_gain_damping", 0.5);
  this->declare_parameter("publish_debug_image", true);
  this->declare_parameter("digit_slowdown_topic", "line_follower/digit_slowdown");
  this->declare_parameter("digit_approach_speed_cap", 0.0);
  this->declare_parameter("digit_slowdown_timeout", 0.25);

  image_topic_ = this->get_parameter("image_topic").as_string();
  cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
  avoid_cmd_topic_ = this->get_parameter("avoid_cmd_topic").as_string();
  detection_cmd_topic_ = this->get_parameter("detection_cmd_topic").as_string();
  debug_image_topic_ = this->get_parameter("debug_image_topic").as_string();
  line_state_topic_ = this->get_parameter("line_state_topic").as_string();
  start_topic_ = this->get_parameter("start_topic").as_string();
  stop_cmd_topic_ = this->get_parameter("stop_cmd_topic").as_string();
  line_centroid_topic_ = this->get_parameter("line_centroid_topic").as_string();

  target_speed_ = this->get_parameter("target_speed").as_double();
  max_speed_ = this->get_parameter("max_speed").as_double();
  min_speed_ = this->get_parameter("min_speed").as_double();
  max_yaw_rate_ = this->get_parameter("max_yaw_rate").as_double();
  kp_ = this->get_parameter("kp").as_double();
  kd_ = std::max(0.0, this->get_parameter("kd").as_double());

  roi_top_ratio_ = this->get_parameter("roi_top_ratio").as_double();
  roi_bottom_ratio_ = this->get_parameter("roi_bottom_ratio").as_double();

  gaussian_kernel_ = this->get_parameter("gaussian_kernel").as_int();
  if (gaussian_kernel_ <= 0) {
    gaussian_kernel_ = 1;
  }
  if (gaussian_kernel_ % 2 == 0) {
    ++gaussian_kernel_;
  }

  binary_threshold_ = this->get_parameter("binary_threshold").as_double();
  morph_kernel_ =
    std::max<int>(1, static_cast<int>(this->get_parameter("morph_kernel").as_int()));
  morph_iterations_ =
    std::max<int>(1, static_cast<int>(this->get_parameter("morph_iterations").as_int()));
  min_contour_area_ = this->get_parameter("min_contour_area").as_double();

  invert_binary_ = this->get_parameter("invert_binary").as_bool();
  use_white_filter_ = this->get_parameter("use_white_filter").as_bool();
  white_h_low_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("white_h_low").as_int()), 0, 180);
  white_h_high_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("white_h_high").as_int()), 0, 180);
  if (white_h_low_ > white_h_high_) {
    std::swap(white_h_low_, white_h_high_);
  }
  white_s_max_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("white_s_max").as_int()), 0, 255);
  white_v_min_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("white_v_min").as_int()), 0, 255);

  use_yellow_filter_ = this->get_parameter("use_yellow_filter").as_bool();
  yellow_h_low_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("yellow_h_low").as_int()), 0, 180);
  yellow_h_high_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("yellow_h_high").as_int()), 0, 180);
  if (yellow_h_low_ > yellow_h_high_) {
    std::swap(yellow_h_low_, yellow_h_high_);
  }
  yellow_s_min_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("yellow_s_min").as_int()), 0, 255);
  yellow_v_min_ = std::clamp<int>(
    static_cast<int>(this->get_parameter("yellow_v_min").as_int()), 0, 255);
  yellow_area_ratio_threshold_ = this->get_parameter("yellow_area_ratio_threshold").as_double();
  yellow_stop_duration_ = this->get_parameter("yellow_stop_duration").as_double();
  yellow_permanent_count_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("yellow_permanent_count").as_int()));
  yellow_clear_frames_required_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("yellow_clear_frames").as_int()));
  enable_visual_finish_stop_ = this->get_parameter("enable_visual_finish_stop").as_bool();
  enable_post_yellow_curve_profile_ =
    this->get_parameter("enable_post_yellow_curve_profile").as_bool();
  post_yellow_curve_start_count_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("post_yellow_curve_start_count").as_int()));
  post_yellow_curve_kp_ = std::max(
    0.5, this->get_parameter("post_yellow_curve_kp").as_double());
  post_yellow_sharp_curve_threshold_ = clamp(
    this->get_parameter("post_yellow_sharp_curve_threshold").as_double(), 0.05, 0.80);
  post_yellow_sharp_curve_speed_ = std::max(
    0.04, this->get_parameter("post_yellow_sharp_curve_speed").as_double());
  post_yellow_base_far_weight_ = clamp(
    this->get_parameter("post_yellow_base_far_weight").as_double(), 0.0, 0.50);
  post_yellow_max_far_weight_ = clamp(
    this->get_parameter("post_yellow_max_far_weight").as_double(),
    post_yellow_base_far_weight_, 0.65);
  finish_black_bar_min_cov_ = clamp(
    this->get_parameter("finish_black_bar_min_cov").as_double(), 0.25, 0.95);
  finish_end_blue_min_ratio_ = clamp(
    this->get_parameter("finish_end_blue_min_ratio").as_double(), 0.20, 0.90);
  finish_end_min_blobs_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("finish_end_min_blobs").as_int()));
  finish_end_min_height_ = std::max<int>(
    6, static_cast<int>(this->get_parameter("finish_end_min_height").as_int()));
  finish_end_min_transitions_ = std::max<int>(
    2, static_cast<int>(this->get_parameter("finish_end_min_transitions").as_int()));
  finish_confirm_frames_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("finish_confirm_frames").as_int()));
  finish_post_yellow_dist_ = std::max(
    0.10, this->get_parameter("finish_post_yellow_dist").as_double());
  finish_post_yellow_sec_ = std::max(
    0.30, this->get_parameter("finish_post_yellow_sec").as_double());
  reverse_brake_enabled_ = this->get_parameter("enable_reverse_brake").as_bool();
  odom_topic_ = this->get_parameter("odom_topic").as_string();
  reverse_speed_ = this->get_parameter("reverse_speed").as_double();
  reverse_max_duration_ = std::max(
    0.0, this->get_parameter("reverse_max_duration").as_double());
  reverse_cutoff_speed_ = std::max(
    0.0, this->get_parameter("reverse_cutoff_speed").as_double());
  reverse_abort_speed_ = std::max(
    0.0, this->get_parameter("reverse_abort_speed").as_double());
  reverse_odom_timeout_ = std::max(
    0.0, this->get_parameter("reverse_odom_timeout").as_double());
  if (reverse_speed_ > 0.0) {
    RCLCPP_WARN(
      this->get_logger(),
      "reverse_speed must be negative; disabling reverse braking for this run.");
    reverse_speed_ = 0.0;
  }
  reverse_brake_enabled_ = reverse_brake_enabled_ &&
    reverse_speed_ < 0.0 && reverse_max_duration_ > 0.0;
  enable_intersection_probe_ = this->get_parameter("enable_intersection_probe").as_bool();
  intersection_band_height_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("intersection_band_height").as_int()));
  intersection_dark_ratio_threshold_ =
    this->get_parameter("intersection_dark_ratio_threshold").as_double();
  intersection_turn_speed_ = this->get_parameter("intersection_turn_speed").as_double();
  intersection_turn_yaw_rate_ = this->get_parameter("intersection_turn_yaw_rate").as_double();
  intersection_turn_duration_ = this->get_parameter("intersection_turn_duration").as_double();
  intersection_cooldown_ = this->get_parameter("intersection_cooldown").as_double();
  enable_red_filter_ = this->get_parameter("enable_red_filter").as_bool();
  enable_red_digit_mask_ = this->get_parameter("enable_red_digit_mask").as_bool();
  red_digit_detection_topic_ = this->get_parameter("red_digit_detection_topic").as_string();
  {
    RedDigitMaskConfig dmcfg;
    dmcfg.min_confidence = clamp(
      this->get_parameter("red_digit_mask_min_conf").as_double(), 0.05, 0.99);
    dmcfg.timeout_sec = clamp(
      this->get_parameter("red_digit_mask_timeout_sec").as_double(), 0.05, 1.50);
    dmcfg.pad_px = std::clamp<int>(
      static_cast<int>(this->get_parameter("red_digit_mask_pad_px").as_int()), 0, 80);
    dmcfg.pad_bottom_px = std::clamp<int>(
      static_cast<int>(this->get_parameter("red_digit_mask_pad_bottom_px").as_int()), 0, 120);
    red_digit_mask_filter_.set_config(dmcfg);
  }
  enable_blue_digit_bridge_ = this->get_parameter("enable_blue_digit_bridge").as_bool();
  red_h_low_1_ = this->get_parameter("red_h_low_1").as_int();
  red_h_high_1_ = this->get_parameter("red_h_high_1").as_int();
  red_h_low_2_ = this->get_parameter("red_h_low_2").as_int();
  red_h_high_2_ = this->get_parameter("red_h_high_2").as_int();
  red_s_min_ = this->get_parameter("red_s_min").as_int();
  red_v_min_ = this->get_parameter("red_v_min").as_int();
  red_area_ratio_threshold_ = this->get_parameter("red_area_ratio_threshold").as_double();
  red_turn_yaw_ = this->get_parameter("red_turn_yaw").as_double();
  red_turn_linear_ = this->get_parameter("red_turn_linear").as_double();
  red_turn_duration_ = this->get_parameter("red_turn_duration").as_double();
  red_vote_frames_ = std::max<int>(1, this->get_parameter("red_vote_frames").as_int());
  red_latch_clear_frames_ = std::max<int>(1, static_cast<int>(this->get_parameter("red_latch_clear_frames").as_int()));
  red_divider_angle_deg_ = this->get_parameter("red_divider_angle_deg").as_double();
  red_divider_angle_rad_ = red_divider_angle_deg_ * (M_PI / 180.0);
  enable_red_predictive_speed_ =
    this->get_parameter("enable_red_predictive_speed").as_bool();
  red_predictive_max_lat_accel_ = std::max(
    0.15, this->get_parameter("red_predictive_max_lat_accel").as_double());

  enable_tjunction_merge_ = this->get_parameter("enable_tjunction_merge").as_bool();
  tjunction_merge_direction_ =
    this->get_parameter("tjunction_merge_direction").as_int() >= 0 ? 1 : -1;
  tjunction_arm_yellow_count_ = std::max<int>(
    0, static_cast<int>(this->get_parameter("tjunction_arm_yellow_count").as_int()));
  tjunction_min_arm_dist_ = std::max(0.0, this->get_parameter("tjunction_min_arm_dist").as_double());
  tjunction_min_arm_time_ = std::max(0.0, this->get_parameter("tjunction_min_arm_time").as_double());
  tjunction_min_narrow_frames_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("tjunction_min_narrow_frames").as_int()));
  tjunction_min_full_rows_ = std::max<int>(
    5, static_cast<int>(this->get_parameter("tjunction_min_full_rows").as_int()));
  tjunction_merge_speed_ = std::max(0.05, this->get_parameter("tjunction_merge_speed").as_double());
  tjunction_merge_yaw_ = std::max(0.3, this->get_parameter("tjunction_merge_yaw").as_double());
  tjunction_min_duration_ = std::max(0.2, this->get_parameter("tjunction_min_duration").as_double());
  tjunction_max_duration_ = std::max(
    tjunction_min_duration_ + 0.2, this->get_parameter("tjunction_max_duration").as_double());
  tjunction_top_dark_min_ = clamp(
    this->get_parameter("tjunction_top_dark_min").as_double(), 0.30, 0.99);
  tjunction_upper_road_max_ = clamp(
    this->get_parameter("tjunction_upper_road_max").as_double(), 0.10, 0.95);
  tjunction_exit_upper_road_min_ = clamp(
    this->get_parameter("tjunction_exit_upper_road_min").as_double(), 0.10, 0.85);
  tjunction_max_arm_dist_ = std::max(
    0.0, this->get_parameter("tjunction_max_arm_dist").as_double());
  tjunction_confirm_frames_ = std::max<int>(
    1, static_cast<int>(this->get_parameter("tjunction_confirm_frames").as_int()));
  tjunction_adaptive_handoff_ = this->get_parameter("tjunction_adaptive_handoff").as_bool();
  tjunction_approach_speed_cap_ = std::max(
    0.0, this->get_parameter("tjunction_approach_speed_cap").as_double());

  enable_fork_map_memory_shadow_ =
    this->get_parameter("enable_fork_map_memory_shadow").as_bool();
  enable_fork_map_memory_tmerge_arm_ =
    this->get_parameter("enable_fork_map_memory_tmerge_arm").as_bool();
  fork_map_state_topic_ = this->get_parameter("fork_map_state_topic").as_string();

  enable_dual_map_memory_ =
    this->get_parameter("enable_dual_map_memory").as_bool();
  map_memory_type_ = this->get_parameter("map_memory_type").as_string();
  dual_map_memory_shadow_only_ =
    this->get_parameter("dual_map_memory_shadow_only").as_bool();
  dual_map_state_topic_ =
    this->get_parameter("dual_map_state_topic").as_string();

  enable_ground_cone_avoidance_ =
    this->get_parameter("enable_ground_cone_avoidance").as_bool();
  ground_cone_shadow_only_ =
    this->get_parameter("ground_cone_shadow_only").as_bool();
  ground_cone_calibration_file_ =
    this->get_parameter("ground_cone_calibration_file").as_string();
  ground_cone_state_topic_ =
    this->get_parameter("ground_cone_state_topic").as_string();

  GroundConeConfig gcfg;
  gcfg.vehicle_half_width_m = std::max(
    0.05, this->get_parameter("ground_cone_vehicle_half_width").as_double());
  gcfg.front_overhang_m = std::max(
    0.05, this->get_parameter("ground_cone_front_overhang").as_double());
  gcfg.rear_overhang_m = std::max(
    0.03, this->get_parameter("ground_cone_rear_overhang").as_double());
  gcfg.safety_margin_m = std::max(
    0.0, this->get_parameter("ground_cone_safety_margin").as_double());
  gcfg.rear_clear_margin_m = std::max(
    0.01, this->get_parameter("ground_cone_rear_clear_margin").as_double());
  gcfg.max_lat_accel_mps2 = std::max(
    0.15, this->get_parameter("ground_cone_max_lat_accel").as_double());
  gcfg.recovery_sec = std::max(
    0.15, this->get_parameter("ground_cone_recovery_sec").as_double());
  gcfg.min_pass_speed_mps = std::max(
    0.10, this->get_parameter("ground_cone_min_pass_speed").as_double());
  gcfg.max_pass_speed_mps = std::max(
    gcfg.min_pass_speed_mps, this->get_parameter("ground_cone_max_pass_speed").as_double());
  gcfg.tight_gap_speed_mps = std::clamp(
    this->get_parameter("ground_cone_tight_gap_speed").as_double(),
    gcfg.min_pass_speed_mps, gcfg.max_pass_speed_mps);
  gcfg.lock_dist_m = std::clamp(
    this->get_parameter("ground_cone_lock_dist").as_double(), 0.28, 0.78);
  gcfg.preview_override_control =
    this->get_parameter("ground_cone_preview_override").as_bool();
  gcfg.max_yaw_rate_rps = std::min(
    max_yaw_rate_,
    std::max(0.40, this->get_parameter("red_avoid_max_yaw_rate").as_double()));
  ground_cone_avoidance_.set_config(gcfg);

  if (enable_ground_cone_avoidance_) {
    GroundHomography gh;
    const std::string cal_hint = ground_cone_calibration_file_.empty() ?
      std::string("config/precision_parking/ground_checked_20261030.json") :
      ground_cone_calibration_file_;
    if (gh.load_from_json_with_search(cal_hint)) {
      ground_cone_avoidance_.set_homography(gh);
      RCLCPP_INFO(
        this->get_logger(),
        "[GroundCone] Loaded homography calibration (%s, mode=%s, front=%.3fm, hw=%.3fm, rear=%.3fm).",
        cal_hint.c_str(), ground_cone_shadow_only_ ? "SHADOW" : "ACTIVE",
        gcfg.front_overhang_m, gcfg.vehicle_half_width_m, gcfg.rear_overhang_m);
    } else {
      RCLCPP_ERROR(
        this->get_logger(),
        "[GroundCone] Failed to load validated homography from '%s'; disabling ground cone avoidance.",
        cal_hint.c_str());
      enable_ground_cone_avoidance_ = false;
    }
  }

  enable_ground_cone_traj_planner_ =
    this->get_parameter("enable_ground_cone_traj_planner").as_bool();
  ground_cone_traj_shadow_only_ =
    this->get_parameter("ground_cone_traj_shadow_only").as_bool();
  ground_cone_traj_state_topic_ =
    this->get_parameter("ground_cone_traj_state_topic").as_string();
  ConeTrajConfig tcfg;
  tcfg.vehicle_half_width_m = gcfg.vehicle_half_width_m;
  tcfg.front_overhang_m = gcfg.front_overhang_m;
  tcfg.rear_overhang_m = gcfg.rear_overhang_m;
  tcfg.wheelbase_m = std::clamp(
    this->get_parameter("ground_cone_traj_wheelbase").as_double(), 0.08, 0.30);
  tcfg.min_cone_clearance_m = std::clamp(
    this->get_parameter("ground_cone_traj_min_cone_clear").as_double(), 0.005, 0.08);
  tcfg.min_border_clearance_m = std::clamp(
    this->get_parameter("ground_cone_traj_min_border_clear").as_double(), 0.0, 0.06);
  tcfg.control_latency_sec = std::clamp(
    this->get_parameter("ground_cone_traj_latency_sec").as_double(), 0.0, 0.25);
  tcfg.max_lat_accel_mps2 = std::max(
    0.15, this->get_parameter("ground_cone_traj_max_lat_accel").as_double());
  tcfg.min_pass_speed_mps = std::max(
    0.10, this->get_parameter("ground_cone_traj_min_speed").as_double());
  tcfg.max_pass_speed_mps = std::max(tcfg.min_pass_speed_mps, gcfg.max_pass_speed_mps);
  tcfg.max_yaw_rate_rps = std::max(0.40, std::min(max_yaw_rate_, gcfg.max_yaw_rate_rps));
  tcfg.rear_clear_margin_m = gcfg.rear_clear_margin_m;
  tcfg.blocked_confirm_frames = static_cast<int>(std::clamp<int64_t>(
    this->get_parameter("ground_cone_traj_blocked_confirm_frames").as_int(), 1, 10));
  ground_cone_traj_planner_.set_config(tcfg);
  if (enable_ground_cone_traj_planner_) {
    GroundHomography tgh = ground_cone_avoidance_.homography();
    if (!tgh.valid) {
      const std::string cal_hint = ground_cone_calibration_file_.empty() ?
        std::string("config/precision_parking/ground_checked_20261030.json") :
        ground_cone_calibration_file_;
      if (!tgh.load_from_json_with_search(cal_hint)) {
        tgh = GroundHomography::checked_default_20261030();
      }
    }
    ground_corridor_tracker_.set_homography(tgh);
    ground_cone_traj_planner_.set_homography(tgh);
    RCLCPP_INFO(
      this->get_logger(),
      "[GroundConeTraj] Initialized (mode=%s, hw=%.3fm, min_cone=%.3fm, min_border=%.3fm, lat=%.2fs).",
      ground_cone_traj_shadow_only_ ? "SHADOW" : "ACTIVE",
      tcfg.vehicle_half_width_m, tcfg.min_cone_clearance_m,
      tcfg.min_border_clearance_m, tcfg.control_latency_sec);
  }

  enable_finish_stop_controller_ =
    this->get_parameter("enable_finish_stop_controller").as_bool();
  finish_stop_shadow_only_ =
    this->get_parameter("finish_stop_shadow_only").as_bool();
  finish_stop_state_topic_ =
    this->get_parameter("finish_stop_state_topic").as_string();
  FinishStopConfig fscfg;
  fscfg.front_overhang_m = gcfg.front_overhang_m;
  fscfg.arm_finish_likelihood_min = clamp(
    this->get_parameter("finish_stop_arm_likelihood").as_double(), 0.15, 0.95);
  fscfg.lock_confirm_frames = finish_confirm_frames_;
  fscfg.approach_speed_cap_mps = std::max(
    0.15, this->get_parameter("finish_stop_approach_speed_cap").as_double());
  fscfg.brake_decel_mps2 = std::max(
    0.40, this->get_parameter("finish_stop_brake_decel").as_double());
  fscfg.stop_margin_m = clamp(
    this->get_parameter("finish_stop_margin_m").as_double(), 0.0, 0.35);
  fscfg.settled_hold_sec = clamp(
    this->get_parameter("finish_stop_settled_sec").as_double(), 0.08, 1.0);
  fscfg.reverse_brake_speed_mps = reverse_speed_;
  fscfg.reverse_cutoff_speed_mps = std::max(0.05, reverse_cutoff_speed_);
  fscfg.reverse_brake_max_sec = reverse_max_duration_;
  finish_stop_controller_.set_config(fscfg);
  if (enable_finish_stop_controller_) {
    GroundHomography fs_gh = ground_cone_avoidance_.homography();
    if (!fs_gh.valid) {
      const std::string cal_hint = ground_cone_calibration_file_.empty() ?
        std::string("config/precision_parking/ground_checked_20261030.json") :
        ground_cone_calibration_file_;
      if (!fs_gh.load_from_json_with_search(cal_hint)) {
        fs_gh = GroundHomography::checked_default_20261030();
      }
    }
    finish_stop_controller_.set_homography(fs_gh);
  }

  enable_smart_line_lost_recovery_ =
    this->get_parameter("enable_smart_line_lost_recovery").as_bool();
  smart_lost_state_topic_ =
    this->get_parameter("smart_lost_state_topic").as_string();
  LineLostConfig llcfg;
  llcfg.coast_speed_mps = std::max(
    0.05, this->get_parameter("smart_lost_recovery_speed").as_double());
  llcfg.search_speed_mps = std::max(
    0.05, this->get_parameter("smart_lost_search_speed").as_double());
  llcfg.max_yaw_rate_rps = std::max(0.2, max_yaw_rate_);
  llcfg.max_lost_dist_m = std::max(
    0.15, this->get_parameter("smart_lost_max_dist_m").as_double());
  llcfg.max_lost_yaw_deg = std::max(
    15.0, this->get_parameter("smart_lost_max_yaw_deg").as_double());
  llcfg.max_lost_time_sec = std::max(
    0.30, this->get_parameter("smart_lost_max_time_sec").as_double());
  line_lost_recovery_.set_config(llcfg);

  enable_dynamic_speed_planner_ =
    this->get_parameter("enable_dynamic_speed_planner").as_bool();
  speed_planner_state_topic_ =
    this->get_parameter("speed_planner_state_topic").as_string();

  line_lost_stop_time_ = this->get_parameter("line_lost_stop_time").as_double();
  speed_gain_damping_ = this->get_parameter("speed_gain_damping").as_double();
  publish_debug_image_ = this->get_parameter("publish_debug_image").as_bool();
  digit_slowdown_topic_ = this->get_parameter("digit_slowdown_topic").as_string();
  digit_approach_speed_cap_ = std::max(
    0.0, this->get_parameter("digit_approach_speed_cap").as_double());
  digit_slowdown_timeout_ = std::max(
    0.05, this->get_parameter("digit_slowdown_timeout").as_double());

  DynamicSpeedConfig spcfg;
  spcfg.cruise_speed_mps = std::max(
    0.10, this->get_parameter("speed_planner_cruise_speed").as_double());
  spcfg.min_speed_mps = std::max(0.05, min_speed_);
  spcfg.max_speed_mps = std::max(spcfg.min_speed_mps, max_speed_);
  spcfg.max_lat_accel_mps2 = std::max(
    0.10, this->get_parameter("speed_planner_max_lat_accel").as_double());
  spcfg.plan_decel_mps2 = std::max(
    0.20, this->get_parameter("speed_planner_plan_decel").as_double());
  spcfg.max_accel_mps2 = std::max(
    0.20, this->get_parameter("speed_planner_max_accel").as_double());
  spcfg.exit_boost_accel_mps2 = std::max(
    spcfg.max_accel_mps2,
    this->get_parameter("speed_planner_exit_boost_accel").as_double());
  spcfg.brake_margin_m = clamp(
    this->get_parameter("speed_planner_brake_margin_m").as_double(), 0.0, 0.40);
  if (digit_approach_speed_cap_ > 0.0) {
    spcfg.digit_speed_cap_mps = digit_approach_speed_cap_;
  }
  dynamic_speed_planner_.set_config(spcfg);
}

void LineFollowerNode::setup_interfaces()
{
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
  if (!avoid_cmd_topic_.empty() && avoid_cmd_topic_ != cmd_vel_topic_) {
    avoid_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(avoid_cmd_topic_, 10);
  }
  stop_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(stop_cmd_topic_, 10);
  state_pub_ = this->create_publisher<std_msgs::msg::String>(line_state_topic_, 10);
  if (enable_fork_map_memory_shadow_ && !fork_map_state_topic_.empty()) {
    fork_map_state_pub_ = this->create_publisher<std_msgs::msg::String>(fork_map_state_topic_, 10);
  }
  if (enable_dual_map_memory_ && !dual_map_state_topic_.empty()) {
    dual_map_state_pub_ = this->create_publisher<std_msgs::msg::String>(dual_map_state_topic_, 10);
  }
  if (enable_finish_stop_controller_ && !finish_stop_state_topic_.empty()) {
    finish_stop_state_pub_ =
      this->create_publisher<std_msgs::msg::String>(finish_stop_state_topic_, 10);
  }
  if (enable_smart_line_lost_recovery_ && !smart_lost_state_topic_.empty()) {
    line_lost_state_pub_ =
      this->create_publisher<std_msgs::msg::String>(smart_lost_state_topic_, 10);
  }
  if (enable_dynamic_speed_planner_ && !speed_planner_state_topic_.empty()) {
    speed_planner_state_pub_ =
      this->create_publisher<std_msgs::msg::String>(speed_planner_state_topic_, 10);
  }
  if (enable_ground_cone_avoidance_ && !ground_cone_state_topic_.empty()) {
    ground_cone_state_pub_ =
      this->create_publisher<std_msgs::msg::String>(ground_cone_state_topic_, 10);
  }
  ground_cone_last_log_time_ = this->now();
  if (enable_ground_cone_traj_planner_ && !ground_cone_traj_state_topic_.empty()) {
    ground_cone_traj_state_pub_ =
      this->create_publisher<std_msgs::msg::String>(ground_cone_traj_state_topic_, 10);
  }
  ground_cone_traj_last_log_time_ = this->now();
  centroid_pub_ = this->create_publisher<geometry_msgs::msg::Point>(line_centroid_topic_, 10);

  // 队列深度 1（保持 RELIABLE 与 camera.py 匹配）：始终消费最新一帧，消除 0.3s+ 图像积压延迟
  rmw_qos_profile_t image_qos = rmw_qos_profile_default;
  image_qos.depth = 1;
  image_sub_ = image_transport::create_subscription(
    this,
    image_topic_,
    std::bind(&LineFollowerNode::image_callback, this, std::placeholders::_1),
    "raw",
    image_qos);

  start_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    start_topic_, 10, std::bind(&LineFollowerNode::start_callback, this, std::placeholders::_1));

  // Always subscribe to odom (used by reverse brake and T-junction post-fork travel gate).
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::QoS(10),
    std::bind(&LineFollowerNode::odom_callback, this, std::placeholders::_1));

  if ((enable_tjunction_merge_ || enable_dual_map_memory_) && !detection_cmd_topic_.empty()) {
    det_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      detection_cmd_topic_, rclcpp::QoS(10),
      std::bind(&LineFollowerNode::detection_cmd_callback, this, std::placeholders::_1));
  }
  if (!digit_slowdown_topic_.empty()) {
    digit_slowdown_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      digit_slowdown_topic_, rclcpp::QoS(10),
      std::bind(&LineFollowerNode::digit_slowdown_callback, this, std::placeholders::_1));
  }
  if (enable_red_digit_mask_ && !red_digit_detection_topic_.empty()) {
    detection_targets_sub_ = this->create_subscription<ai_msgs::msg::PerceptionTargets>(
      red_digit_detection_topic_, rclcpp::QoS(10).best_effort(),
      std::bind(&LineFollowerNode::detection_targets_callback, this, std::placeholders::_1));
  }

  if (reverse_brake_enabled_) {
    reverse_brake_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&LineFollowerNode::reverse_brake_timer_callback, this));
    RCLCPP_WARN(
      this->get_logger(),
      "EXPERIMENTAL reverse brake enabled: speed=%.3f m/s, max=%.3f s, "
      "cutoff=%.3f m/s, abort=%.3f m/s, odom='%s'.",
      reverse_speed_, reverse_max_duration_, reverse_cutoff_speed_,
      reverse_abort_speed_, odom_topic_.c_str());
  }

  if (publish_debug_image_) {
    debug_pub_ = image_transport::create_publisher(this, debug_image_topic_);
    debug_enabled_ = true;
  }
}

void LineFollowerNode::start_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
  const bool new_state = msg->data;

  if (new_state == start_enabled_) {
    return;
  }

  const bool old_state = start_enabled_;

  // 上一圈已触发永久停车，或中途按空格暂停 >= 2.0s（如搬回车回起点重新发车）后再次启动，
  // 自动重置新一圈状态（清零黄线计数与 T-merge 锁存），避免不重启直接重跑时 T-merge 失效冲出赛道。
  const double paused_sec = pause_time_valid_ ? (this->now() - pause_start_time_).seconds() : 0.0;
  const bool long_pause_reset = pause_time_valid_ && paused_sec >= 2.0;
  if (!old_state && new_state && (permanent_stop_ || long_pause_reset)) {
    const bool was_perm = permanent_stop_;
    yellow_line_detection_count_ = 0;
    yellow_last_dist_valid_ = false;
    yellow_line_stop_active_ = false;
    tjunction_armed_yellow_count_ = -1;
    yellow_line_latched_ = false;
    yellow_clear_frames_ = 0;
    permanent_stop_ = false;
    visual_finish_pre_hits_ = 0;
    visual_finish_confirm_frames_ = 0;
    visual_finish_window_active_ = false;
    visual_finish_window_start_dist_ = odom_total_dist_m_;
    visual_finish_window_start_time_ = this->now();
    reverse_brake_active_ = false;
    yellow_line_detection_time_ = this->now();

    red_left_votes_ = 0;
    red_right_votes_ = 0;
    red_committed_dir_ = 0;
    red_clear_frames_ = 0;
    red_turning_ = false;
    red_last_active_valid_ = false;
    red_last_was_zone_or_line_ = false;
    red_turn_end_time_ = this->now();
    prev_err_valid_ = false;
    filtered_d_err_ = 0.0;
    tjunction_armed_ = false;
    tjunction_active_ = false;
    tjunction_done_ = false;
    tjunction_narrow_frames_ = 0;
    tjunction_wall_confirm_ = 0;
    tjunction_start_yaw_valid_ = false;
    tjunction_start_yaw_rad_ = 0.0;
    post_yellow_curve_logged_ = false;
    fork_map_memory_.reset_lap(odom_total_dist_m_, odom_unwrapped_yaw_rad_, true);
    fork_map_last_logged_segment_ = ForkSegment::START_CORRIDOR;
    fork_map_last_logged_branch_ = ForkBranch::UNKNOWN;
    fork_map_last_arm_ = false;
    fork_map_last_log_dist_m_ = -1.0;
    ring_map_memory_.reset_lap(odom_total_dist_m_, odom_unwrapped_yaw_rad_, true);
    active_track_map_snapshot_ = TrackMapSnapshot{};
    dual_map_last_logged_seg_.clear();
    dual_map_last_logged_branch_.clear();
    dual_map_last_log_dist_m_ = -1.0;
    det_turn_pulse_dir_ = 0;
    det_right_pulse_active_ = false;
    digit_slowdown_active_ = false;
    red_digit_mask_filter_.reset();
    ground_cone_avoidance_.reset();
    ground_cone_last_logged_phase_ = GroundConePhase::IDLE;
    ground_corridor_tracker_.reset();
    ground_cone_traj_planner_.reset();
    ground_cone_traj_last_phase_ = ConeTrajPhase::IDLE;
    finish_stop_controller_.reset();
    finish_stop_last_logged_state_ = FinishStopState::IDLE;
    line_lost_recovery_.reset();
    line_lost_last_logged_phase_ = LineLostPhase::TRACKING;
    dynamic_speed_planner_.reset();
    speed_planner_last_logged_tag_ = SpeedLimiterTag::CRUISE;

    intersection_active_ = false;
    intersection_end_time_ = this->now();
    intersection_cooldown_until_ = this->now();

    last_detection_time_ = this->now();
    last_state_ = TrackState::LOST;

    RCLCPP_INFO(
      this->get_logger(),
      "New lap reset (%s): yellow count=0, tjunction reset, permanent stop cleared.",
      was_perm ? "after permanent stop" : "after >=2s pause");
  }

  if (!old_state && new_state &&
      line_lost_recovery_.phase() == LineLostPhase::SAFETY_ABORT)
  {
    line_lost_recovery_.reset();
    line_lost_last_logged_phase_ = LineLostPhase::TRACKING;
    dynamic_speed_planner_.reset();
    speed_planner_last_logged_tag_ = SpeedLimiterTag::CRUISE;
  }

  start_enabled_ = new_state;

  // 暂停后清空连续弯、避障锁存与微分历史，重新启动时由当前画面重新判断。
  if (!start_enabled_) {
    digit_slowdown_active_ = false;
    red_digit_mask_filter_.reset();
    pause_start_time_ = this->now();
    pause_time_valid_ = true;
    g_curve_assist = CurveAssistRuntime{};
    red_committed_dir_ = 0;
    red_clear_frames_ = 0;
    red_slew_initialized_ = false;
    red_last_active_valid_ = false;
    red_last_was_zone_or_line_ = false;
    prev_err_valid_ = false;
    filtered_d_err_ = 0.0;
    tjunction_active_ = false;
    tjunction_wall_confirm_ = 0;
    if (reverse_brake_active_) {
      reverse_brake_active_ = false;
      publish_cmd_vel(0.0, 0.0, true);
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Start signal changed: %s -> %s",
    old_state ? "true" : "false",
    start_enabled_ ? "true" : "false");
}

void LineFollowerNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const auto now = this->now();
  const double v = msg->twist.twist.linear.x;
  odom_x_m_ = msg->pose.pose.position.x;
  odom_y_m_ = msg->pose.pose.position.y;
  const auto & q = msg->pose.pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double raw_yaw = std::atan2(siny_cosp, cosy_cosp);
  if (odom_yaw_initialized_) {
    double dy = raw_yaw - odom_prev_raw_yaw_;
    while (dy > M_PI) {
      dy -= 2.0 * M_PI;
    }
    while (dy < -M_PI) {
      dy += 2.0 * M_PI;
    }
    odom_unwrapped_yaw_rad_ += dy;
  } else {
    odom_yaw_initialized_ = true;
  }
  odom_prev_raw_yaw_ = raw_yaw;
  odom_angular_z_ = msg->twist.twist.angular.z;

  if (odom_received_) {
    const double dt = (now - odom_receive_time_).seconds();
    if (dt > 0.0 && dt < 0.5) {
      odom_total_dist_m_ += std::abs(v) * dt;
    }
  }
  odom_linear_speed_ = v;
  odom_receive_time_ = now;
  odom_received_ = true;
}

void LineFollowerNode::detection_cmd_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!start_enabled_ || !msg) {
    return;
  }
  const auto now = this->now();
  if (std::abs(msg->angular.z) >= 0.20) {
    det_turn_pulse_dir_ = (msg->angular.z > 0.0) ? 1 : -1;
    det_turn_pulse_until_ = now + rclcpp::Duration::from_seconds(0.35);
  }
  if (msg->angular.z <= -0.25) {
    det_right_pulse_active_ = true;
    det_right_pulse_until_ = now + rclcpp::Duration::from_seconds(0.35);
  }
  if (!enable_tjunction_merge_) {
    return;
  }
  // On fork map, turning right (angular.z < -0.25) after yellow count == tjunction_arm_yellow_count_
  // enters the inner shortcut branch that terminates at the ┤ T-junction.
  if (yellow_line_detection_count_ >= tjunction_arm_yellow_count_ &&
      yellow_line_detection_count_ <= tjunction_arm_yellow_count_ + 1 &&
      msg->angular.z <= -0.25 && !tjunction_done_)
  {
    if (!tjunction_armed_) {
      tjunction_armed_ = true;
      tjunction_armed_yellow_count_ = yellow_line_detection_count_;
      tjunction_narrow_frames_ = 0;
      tjunction_wall_confirm_ = 0;
      RCLCPP_INFO(
        this->get_logger(),
        "[T-merge] Inner shortcut branch entered (det ang=%.2f at yellow=%d). "
        "Armed (waiting >=%.2fm / %.1fs & %d narrow frames).",
        msg->angular.z, yellow_line_detection_count_,
        tjunction_min_arm_dist_, tjunction_min_arm_time_, tjunction_min_narrow_frames_);
    }
    // Keep updating anchor until the digit turn finishes so post-turn travel distance
    // is measured strictly AFTER exiting the fork-2 Y-split.
    tjunction_last_det_time_ = now;
    tjunction_arm_dist_m_ = odom_total_dist_m_;
    tjunction_narrow_frames_ = 0;
    tjunction_wall_confirm_ = 0;
  }
}

void LineFollowerNode::detection_targets_callback(
  const ai_msgs::msg::PerceptionTargets::SharedPtr msg)
{
  if (!msg || !enable_red_digit_mask_) {
    return;
  }
  std::vector<RawDigitDetection> dets;
  dets.reserve(msg->targets.size());
  for (const auto & target : msg->targets) {
    for (const auto & roi : target.rois) {
      if (roi.rect.width <= 0 || roi.rect.height <= 0) {
        continue;
      }
      dets.push_back(RawDigitDetection{
        roi.type,
        static_cast<double>(roi.confidence),
        static_cast<int>(roi.rect.x_offset),
        static_cast<int>(roi.rect.y_offset),
        static_cast<int>(roi.rect.width),
        static_cast<int>(roi.rect.height)});
    }
  }
  red_digit_mask_filter_.update(this->now().seconds(), dets, 640, 480);
}

void LineFollowerNode::digit_slowdown_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  digit_slowdown_active_ = msg->data;
  digit_slowdown_time_ = this->now();
  speed_planner_last_log_time_ = this->now();
  det_turn_pulse_until_ = this->now();
  det_right_pulse_until_ = this->now();
}

void LineFollowerNode::reverse_brake_timer_callback()
{
  if (!reverse_brake_active_) {
    return;
  }

  const auto now = this->now();
  const double elapsed = (now - reverse_brake_start_time_).seconds();
  const double odom_age = odom_received_ ? (now - odom_receive_time_).seconds() : 1e9;
  const char * stop_reason = nullptr;

  if (!start_enabled_) {
    stop_reason = "start paused";
  } else if (elapsed >= reverse_max_duration_) {
    stop_reason = "maximum pulse duration reached";
  } else if (!odom_received_ || odom_age < 0.0 || odom_age > reverse_odom_timeout_) {
    stop_reason = "odom is not fresh";
  } else if (odom_linear_speed_ <= -reverse_abort_speed_) {
    stop_reason = "reverse motion limit reached";
  } else if (odom_linear_speed_ <= reverse_cutoff_speed_) {
    stop_reason = "forward speed cutoff reached";
  }

  if (stop_reason != nullptr) {
    reverse_brake_active_ = false;
    publish_cmd_vel(0.0, 0.0, true);
    RCLCPP_INFO(
      this->get_logger(), "Reverse brake ended: %s (odom_v=%.3f m/s, age=%.3f s).",
      stop_reason, odom_linear_speed_, odom_age);
    return;
  }

  publish_cmd_vel(reverse_speed_, 0.0, true);
}

void LineFollowerNode::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  cv::Mat frame_bgr;
  try {
    frame_bgr = cv_bridge::toCvShare(msg, "bgr8")->image.clone();
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
    return;
  }

  auto result_opt = process_image(frame_bgr);

  if (!start_enabled_) {
    // 停车等待期间不累计连续弯判定、不发布有效质心，避免起步前/终点触发数字转向。
    g_curve_assist = CurveAssistRuntime{};
    dynamic_speed_planner_.reset();
    ground_corridor_tracker_.reset();
    ground_cone_traj_planner_.reset();

    static rclcpp::Time last_log_time = this->now();
    rclcpp::Time current_time = this->now();
    if ((current_time - last_log_time).seconds() > 2.0) {
      RCLCPP_INFO(this->get_logger(), "Line follower is not started, waiting for start signal...");
      last_log_time = current_time;
    }
    // 未启动时不继承上一段运动的转向预瞄状态。
    curve_preview_yaw_initialized_ = false;
    prev_err_valid_ = false;
    // 未启动时仍保留基础调试图。
    if (result_opt && debug_enabled_) {
      publish_debug_image(msg, frame_bgr, *result_opt);
    }

    publish_cmd_vel(0.0, 0.0, true, false);
    return;
  }

  const auto now = this->now();

  double linear_speed = 0.0;
  double yaw_rate = 0.0;
  TrackState current_state = TrackState::LOST;
  bool publish_stop_cmd = false;
  bool publish_avoid_cmd = false;
  bool tjunction_triggered_this_tick = false;
  bool tjunction_completed_this_tick = false;

  // ============================================================
  // 红色避障检测与投票（双路：实心红锥 + 镂空红禁行区；最近威胁优先 + 方向锁存）
  // ============================================================
  const bool soft_red_enabled =
    this->get_parameter("enable_soft_red_avoidance").as_bool();
  const double red_soft_yaw =
    std::max(0.0, this->get_parameter("red_soft_yaw").as_double());
  const double red_zone_soft_yaw =
    std::max(0.0, this->get_parameter("red_zone_soft_yaw").as_double());
  const double red_near_ratio = clamp(
    this->get_parameter("red_near_ratio").as_double(), 0.0, 1.0);
  const double red_very_close_ratio = clamp(
    this->get_parameter("red_very_close_ratio").as_double(), 0.0, 1.0);
  const double red_corridor_half_width_ratio = clamp(
    this->get_parameter("red_corridor_half_width_ratio").as_double(), 0.0, 1.0);
  const double red_soft_speed =
    std::max(0.0, this->get_parameter("red_soft_speed").as_double());
  const double red_min_forward_speed =
    std::max(0.01, this->get_parameter("red_min_forward_speed").as_double());
  const bool passable_gap_enabled =
    this->get_parameter("enable_passable_gap_red_avoid").as_bool();
  const bool red_enable_intrusion_scaling =
    this->get_parameter("red_enable_intrusion_scaling").as_bool();
  const double red_cone_clear_margin = clamp(
    this->get_parameter("red_cone_clear_margin").as_double(), 0.05, 0.45);
  const double red_zone_clear_margin = clamp(
    this->get_parameter("red_zone_clear_margin").as_double(), 0.05, 0.45);
  const double red_intrusion_full_ratio = clamp(
    this->get_parameter("red_intrusion_full_ratio").as_double(), 0.25, 0.70);

  const double line_lost_forward_speed =
    std::max(0.01, this->get_parameter("line_lost_forward_speed").as_double());
  const double line_lost_yaw_hold_factor =
    clamp(this->get_parameter("line_lost_yaw_hold_factor").as_double(), 0.0, 1.0);

  const double red_cone_max_curvature = std::max(
    0.0, this->get_parameter("red_cone_max_curvature").as_double());
  const double red_cone_entry_speed = std::max(
    0.0, this->get_parameter("red_cone_entry_speed").as_double());
  const bool cone_preview_lock_enabled =
    (red_cone_entry_speed > 0.0 || red_cone_max_curvature > 0.0);

  bool soft_red_active = false;
  bool cone_entry_preview = false;
  double cone_entry_preview_progress = 0.0;
  double soft_red_yaw_bias = 0.0;
  double red_intrusion_factor = 1.0;

  // 每帧先清理“控制阶段”调试状态；detect_red() 会填充当前帧目标几何信息。
  g_red_avoid.in_corridor = false;
  g_red_avoid.still_blocking = false;
  g_red_avoid.risk = 0.0;
  g_red_avoid.very_close = false;
  g_red_avoid.num_multi_cones = 0U;

  if (enable_red_filter_ && result_opt && result_opt->line_detected) {
    cv::Point2d line_centroid_roi(result_opt->centroid.x, result_opt->centroid.y);

    double side_sign = 0.0;
    cv::Point2d red_center_img, div_base_img, div_target_img;
    bool red_seen = detect_red(
      frame_bgr, *result_opt, line_centroid_roi, side_sign,
      red_center_img, div_base_img, div_target_img, this->now().seconds());

    last_red_overlay_valid_ = red_seen;

    if (red_seen) {
      last_red_center_img_ = red_center_img;
      last_div_base_img_ = div_base_img;
      last_div_target_img_ = div_target_img;

      const double red_bottom_ratio = clamp(g_red_avoid.bottom_ratio, 0.0, 1.0);
      const double eff_near_ratio = clamp(g_red_avoid.effective_near_ratio, 0.0, 1.0);
      const double obs_cx_norm = clamp(
        g_red_avoid.center_img.x / std::max(1.0, static_cast<double>(frame_bgr.cols)), 0.0, 1.0);

      // 若障碍类型切换、目标中心大幅跳变，或整个障碍框已完全越过道路中心到另一侧（如大转弯后），
      // 立即释放旧锁存，绝不允许锁存把车推向障碍所在侧。
      const double box_left_x = static_cast<double>(g_red_avoid.bbox_img.x);
      const double box_right_x = static_cast<double>(g_red_avoid.bbox_img.x + g_red_avoid.bbox_img.width);
      const double road_cx = static_cast<double>(result_opt->centroid.x);
      const bool stale_gap_latch = passable_gap_enabled && (
        (red_committed_dir_ > 0 && g_red_avoid.w_left_px < 35.0 &&
         g_red_avoid.w_right_px >= g_red_avoid.w_left_px + 60.0) ||
        (red_committed_dir_ < 0 && g_red_avoid.w_right_px < 35.0 &&
         g_red_avoid.w_left_px >= g_red_avoid.w_right_px + 60.0));
      const bool stale_dead_end_latch =
        !passable_gap_enabled &&
        g_red_avoid.dead_end_decided &&
        (g_red_avoid.dead_end_dir != 0) &&
        (red_committed_dir_ != 0) &&
        (g_red_avoid.dead_end_dir != red_committed_dir_);
      // When cone preview/lock mode is enabled, keep the chosen side as a cone
      // crosses the image center during a turn so perspective cannot flip steering.
      const bool red_cone_crossed_center =
        cone_preview_lock_enabled &&
        !g_red_avoid.is_red_line && !g_red_avoid.is_red_zone;
      const bool stale_opposite_latch =
        (!red_cone_crossed_center &&
         ((red_committed_dir_ > 0 && box_right_x < road_cx + 15.0) ||
          (red_committed_dir_ < 0 && box_left_x > road_cx - 15.0))) ||
        stale_gap_latch ||
        stale_dead_end_latch;
      const bool zone_type_switched =
        (!passable_gap_enabled && red_enable_intrusion_scaling) ?
        (!red_latch_is_zone_ && g_red_avoid.is_red_zone) :
        (g_red_avoid.is_red_zone != red_latch_is_zone_);
      const bool stale_latch_center_jump =
        !red_cone_crossed_center && std::abs(obs_cx_norm - red_latch_cx_) > 0.28;
      if (red_committed_dir_ != 0 &&
          (stale_opposite_latch ||
           zone_type_switched ||
           stale_latch_center_jump))
      {
        red_committed_dir_ = 0;
        red_left_votes_ = 0;
        red_right_votes_ = 0;
      }

      // 一旦进入近场主动避让（同目标连续跟踪且未完全越过中心线），锁存本次绕行方向，杜绝过锥中段 180° 符号翻转。
      if (soft_red_enabled && red_committed_dir_ != 0 &&
          (cone_preview_lock_enabled || red_bottom_ratio >= eff_near_ratio * 0.85))
      {
        side_sign = static_cast<double>(red_committed_dir_);
      }

      if (side_sign < 0.0) {
        red_left_votes_++;
        red_right_votes_ = 0;
      } else {
        red_right_votes_++;
        red_left_votes_ = 0;
      }

      if (soft_red_enabled) {
        red_turning_ = false;

        const bool vote_confirmed =
          red_committed_dir_ != 0 ||
          red_left_votes_ >= red_vote_frames_ ||
          red_right_votes_ >= red_vote_frames_;

        // 用红障底部中心计算其到未分裂道路行驶方向线的横向距离。
        const cv::Point2d corridor_v = div_target_img - div_base_img;
        const cv::Point2d red_v = g_red_avoid.bottom_img - div_base_img;
        const double corridor_norm = std::hypot(corridor_v.x, corridor_v.y);

        double lateral_distance = 1e9;
        if (corridor_norm > 1e-6) {
          lateral_distance = std::abs(
            corridor_v.x * red_v.y - corridor_v.y * red_v.x) / corridor_norm;
        }

        const double corridor_limit =
          red_corridor_half_width_ratio * static_cast<double>(frame_bgr.cols);
        const bool red_in_corridor = lateral_distance <= corridor_limit;
        g_red_avoid.in_corridor = red_in_corridor;

        const bool red_close = red_bottom_ratio >= eff_near_ratio;
        const bool red_very_close = red_bottom_ratio >= red_very_close_ratio;

        // 障碍内侧边缘仍侵入车身通行宽度时才继续避让，已彻底错到角落则及时释放。
        const double frame_w = std::max(1.0, static_cast<double>(frame_bgr.cols));
        const double red_left_ratio = static_cast<double>(g_red_avoid.bbox_img.x) / frame_w;
        const double red_right_ratio =
          static_cast<double>(g_red_avoid.bbox_img.x + g_red_avoid.bbox_img.width) / frame_w;
        const double fork_cone_clear_margin = clamp(
          this->get_parameter("passable_gap_cone_clear_margin").as_double(), 0.05, 0.30);
        const double clear_margin = passable_gap_enabled ?
          (g_red_avoid.is_red_zone ? 0.33 : (g_red_avoid.is_red_line ? 0.22 : fork_cone_clear_margin)) :
          (g_red_avoid.is_red_zone ? red_zone_clear_margin : red_cone_clear_margin);
        const double inner_ratio =
          (side_sign < 0.0) ? red_right_ratio : (1.0 - red_left_ratio);
        const bool red_still_blocking = inner_ratio >= clear_margin;
        g_red_avoid.still_blocking = red_still_blocking;

        // Opt-in cone lookahead preview & early pass-side lock (Ring S060 digit-pass preset).
        cone_entry_preview = cone_preview_lock_enabled && vote_confirmed &&
          !g_red_avoid.is_red_line && !g_red_avoid.is_red_zone &&
          red_still_blocking && red_bottom_ratio >= 0.04 &&
          lateral_distance <= corridor_limit + 0.08 * frame_w;
        if (cone_entry_preview) {
          if (red_committed_dir_ == 0) {
            red_committed_dir_ = (side_sign < 0.0) ? -1 : 1;
            red_latch_cx_ = obs_cx_norm;
            red_latch_is_zone_ = false;
          }
          side_sign = static_cast<double>(red_committed_dir_);
          const double preview_span = std::max(0.02, eff_near_ratio - 0.04);
          cone_entry_preview_progress = clamp(
            (red_bottom_ratio - 0.04) / preview_span, 0.0, 1.0);
          const double preview_yaw = red_soft_yaw *
            (0.20 + 0.80 * cone_entry_preview_progress);
          soft_red_yaw_bias = (side_sign < 0.0) ? -preview_yaw : preview_yaw;
        }

        bool trigger_gate = false;
        if (passable_gap_enabled) {
          red_intrusion_factor = 1.0;
          const double chosen_gw =
            (side_sign < 0.0) ? g_red_avoid.w_right_px : g_red_avoid.w_left_px;
          const bool narrow_cone_gap =
            (!g_red_avoid.is_red_line && !g_red_avoid.is_red_zone &&
             chosen_gw >= 35.0 && chosen_gw < 0.46 * frame_w);
          trigger_gate = (red_in_corridor || red_very_close || narrow_cone_gap);
        } else {
          if (red_enable_intrusion_scaling) {
            const double intrusion_span = std::max(0.05, red_intrusion_full_ratio - clear_margin);
            red_intrusion_factor = clamp((inner_ratio - clear_margin) / intrusion_span, 0.0, 1.0);
          } else {
            red_intrusion_factor = 1.0;
          }
          const bool very_close_valid =
            red_very_close && (!red_enable_intrusion_scaling || red_intrusion_factor > 0.15);
          const bool red_zone_gate =
            g_red_avoid.is_red_zone &&
            (!red_enable_intrusion_scaling || red_in_corridor || red_intrusion_factor >= 0.20);
          trigger_gate = (red_in_corridor || very_close_valid || red_zone_gate);
        }

        if (vote_confirmed &&
            red_close &&
            red_still_blocking &&
            trigger_gate)
        {
          soft_red_active = true;
          red_clear_frames_ = 0;

          // 进入近距主动避让区后锁存本次目标绕行方向（锥桶默认 >= eff+0.12；开启 cone_preview_lock 时立即锁存）
          const double latch_margin = g_red_avoid.is_red_zone ? 0.04 : 0.12;
          if (red_committed_dir_ == 0 &&
              (cone_preview_lock_enabled || red_bottom_ratio >= eff_near_ratio + latch_margin))
          {
            red_committed_dir_ = (side_sign < 0.0) ? -1 : 1;
            red_latch_cx_ = obs_cx_norm;
            red_latch_is_zone_ = g_red_avoid.is_red_zone;
          }

          double base_avoid_yaw = red_soft_yaw;
          if (g_red_avoid.is_red_line) {
            base_avoid_yaw = std::max(0.0, this->get_parameter("red_line_soft_yaw").as_double());
          } else if (g_red_avoid.is_red_zone) {
            base_avoid_yaw = red_zone_soft_yaw;
          }

          soft_red_yaw_bias =
            (side_sign < 0.0) ? -base_avoid_yaw : base_avoid_yaw;
        } else {
          if (cone_preview_lock_enabled) {
            // A brief trigger-gate gap must not release the side while the same
            // red object remains visible.
            if (red_committed_dir_ == 0) {
              red_clear_frames_ = std::min(red_latch_clear_frames_, red_clear_frames_ + 1);
            } else {
              red_clear_frames_ = 0;
            }
          } else {
            red_clear_frames_++;
            if (red_clear_frames_ >= red_latch_clear_frames_) {
              red_committed_dir_ = 0;
              red_clear_frames_ = 0;
            }
          }
        }
      } else {
        // 旧模式：保持原固定时间控制，便于旧参数文件继续使用。
        if (red_left_votes_ >= red_vote_frames_) {
          const int dir = -1;
          red_turn_yaw_cmd_ =
            clamp(dir * red_turn_yaw_, -max_yaw_rate_, max_yaw_rate_);
          red_turning_ = true;
          red_turn_end_time_ =
            now + rclcpp::Duration::from_seconds(red_turn_duration_);
          red_left_votes_ = 0;
          red_right_votes_ = 0;
        } else if (red_right_votes_ >= red_vote_frames_) {
          const int dir = 1;
          red_turn_yaw_cmd_ =
            clamp(dir * red_turn_yaw_, -max_yaw_rate_, max_yaw_rate_);
          red_turning_ = true;
          red_turn_end_time_ =
            now + rclcpp::Duration::from_seconds(red_turn_duration_);
          red_left_votes_ = 0;
          red_right_votes_ = 0;
        }
      }
    } else {
      red_left_votes_ = 0;
      red_right_votes_ = 0;
      red_clear_frames_++;
      if (red_clear_frames_ >= red_latch_clear_frames_) {
        red_committed_dir_ = 0;
        red_clear_frames_ = 0;
      }

      if (soft_red_enabled) {
        red_turning_ = false;
      } else if (now >= red_turn_end_time_) {
        red_turning_ = false;
      }
    }
  } else {
    last_red_overlay_valid_ = false;
    g_red_avoid.valid = false;
    g_red_avoid.red_line_detected = false;
    g_red_avoid.is_red_line = false;
    g_red_avoid.is_red_zone = false;

    if (soft_red_enabled) {
      red_left_votes_ = 0;
      red_right_votes_ = 0;
      red_clear_frames_++;
      if (red_clear_frames_ >= red_latch_clear_frames_) {
        red_committed_dir_ = 0;
        red_clear_frames_ = 0;
      }
      red_turning_ = false;
    }
  }

  // ============================================================
  // 黄色线计数：一条实体黄线只允许计数一次
  //
  // 第一次看到黄线：锁存 + count++ + 停车
  // 黄线持续存在：不重复计数、不重复触发
  // 连续 yellow_clear_frames_required_ 帧看不到黄色：解除锁存
  // ============================================================
  const bool yellow_detected =
    result_opt && result_opt->yellow_line_detected;

  if (yellow_detected) {
    yellow_clear_frames_ = 0;

    const bool same_yellow_retrigger =
      yellow_last_dist_valid_ &&
      (odom_received_ ?
        ((odom_total_dist_m_ - yellow_last_dist_m_) < 0.45) :
        ((now - yellow_line_detection_time_).seconds() < 1.8));
    if (!yellow_line_latched_ && !same_yellow_retrigger) {
      yellow_line_latched_ = true;
      yellow_line_detection_count_++;
      yellow_line_detection_time_ = now;
      yellow_last_dist_m_ = odom_total_dist_m_;
      yellow_last_dist_valid_ = true;
      if (enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_) {
        fork_map_memory_.on_yellow_line(yellow_line_detection_count_, odom_total_dist_m_);
      }
      if (enable_dual_map_memory_) {
        const bool is_fork_map =
          (map_memory_type_ == "fork") ||
          (map_memory_type_ == "auto" && enable_tjunction_merge_);
        if (is_fork_map && !(enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_)) {
          fork_map_memory_.on_yellow_line(yellow_line_detection_count_, odom_total_dist_m_);
        } else if (!is_fork_map && map_memory_type_ != "none") {
          ring_map_memory_.on_yellow_line(yellow_line_detection_count_, odom_total_dist_m_);
        }
      }
      visual_finish_confirm_frames_ = 0;
      visual_finish_pre_hits_ = 0;
      visual_finish_window_active_ = false;

      reverse_brake_active_ = false;
      if (reverse_brake_enabled_) {
        const double odom_age = odom_received_ ? (now - odom_receive_time_).seconds() : 1e9;
        const bool odom_fresh = odom_received_ && odom_age >= 0.0 &&
          odom_age <= reverse_odom_timeout_;
        if (odom_fresh && odom_linear_speed_ > reverse_cutoff_speed_ &&
          odom_linear_speed_ > -reverse_abort_speed_)
        {
          reverse_brake_active_ = true;
          reverse_brake_start_time_ = now;
          // 立即清除上一条前进指令；20 ms 定时回调再发有界反向脉冲。
          publish_cmd_vel(0.0, 0.0, true);
          RCLCPP_WARN(
            this->get_logger(),
            "Yellow reverse brake triggered: yellow_count=%d, yellow_area_threshold=%.5f, "
            "odom_v=%.3f m/s.",
            yellow_line_detection_count_, yellow_area_ratio_threshold_, odom_linear_speed_);
        } else {
          RCLCPP_WARN(
            this->get_logger(),
            "Reverse brake skipped: odom is stale or speed is already at/below cutoff "
            "(odom_v=%.3f m/s, age=%.3f s). Zero-speed yellow stop remains active.",
            odom_linear_speed_, odom_age);
        }
      }

      RCLCPP_INFO(
        this->get_logger(),
        "New yellow line detected! Count: %d (visual finish stop only; count-based stop disabled)",
        yellow_line_detection_count_);

      // 已移除“按黄线条数直接永停”的逻辑：每条黄线均先进入临停，
      // 仅由下方两层视觉终点检测（收口黑条 + 蓝底白字 END）触发 permanent_stop_。
      // yellow_line_detection_count_ 仅保留用于岔路 ┤ T-merge 解锁与日志统计。
      yellow_line_stop_active_ = true;
      digit_slowdown_active_ = false;

      RCLCPP_INFO(
        this->get_logger(),
        "Temporary yellow stop activated for %.2f s.",
        yellow_stop_duration_);
    }
  } else if (yellow_line_latched_) {
    yellow_clear_frames_++;

    if (yellow_clear_frames_ >= yellow_clear_frames_required_) {
      yellow_line_latched_ = false;
      yellow_clear_frames_ = 0;

      RCLCPP_INFO(
        this->get_logger(),
        "Yellow line cleared. Ready for next yellow line.");
    }
  }

  const double since_yellow_detection =
    (now - yellow_line_detection_time_).seconds();

  // ============================================================
  // 两层终点视觉判停（不依赖固定黄线条数）：
  // 第1层：黄线后紧接连续跨道收口黑条；第2层：黑条紧上方蓝底白字 END（连通块 + 拉直笔画跳变）。
  // 严格仅在黄线临停期间 [0.0s, yellow_stop_duration_) 内生效（已禁用离黄线后的 stage2-post，
  // 彻底杜绝过弯看到蓝岛误停，也不再在终点黄线后二次起步调整）。
  // ============================================================
  if (enable_visual_finish_stop_ && !permanent_stop_ && result_opt) {
    const bool finish_frame_match = result_opt->visual_finish_detected;

    const bool in_stage1_stop =
      yellow_line_stop_active_ &&
      since_yellow_detection >= 0.0 &&
      since_yellow_detection < (yellow_stop_duration_ + 0.30);

    visual_finish_window_active_ = false;
    visual_finish_pre_hits_ = 0;
    if (in_stage1_stop) {
      if (finish_frame_match) {
        visual_finish_confirm_frames_++;
        if (visual_finish_confirm_frames_ >= finish_confirm_frames_) {
          permanent_stop_ = true;
          yellow_line_stop_active_ = false;
          visual_finish_window_active_ = false;
          RCLCPP_INFO(
            this->get_logger(),
            "Final yellow line detected. Permanent stop activated. "
            "(2-layer finish stage1-stop: blk=%.2f, end_B=%.2f, blobs=%d, tr=%d, frames=%d)",
            result_opt->finish_black_cov,
            result_opt->finish_end_blue_ratio,
            result_opt->finish_end_blobs,
            result_opt->finish_end_transitions,
            visual_finish_confirm_frames_);
        }
      } else {
        visual_finish_confirm_frames_ = 0;
      }
    } else {
      visual_finish_confirm_frames_ = 0;
    }
  }

  // ============================================================
  // 交叉口探针
  // ============================================================
  if (enable_intersection_probe_ && result_opt && result_opt->line_detected &&
    !intersection_active_ && now >= intersection_cooldown_until_ &&
    !yellow_line_stop_active_ && !permanent_stop_)
  {
    const cv::Mat & mask = result_opt->binary_mask;
    if (!mask.empty()) {
      int band_h = std::min(intersection_band_height_, mask.rows);
      if (band_h > 0) {
        cv::Rect band_rect(0, 0, mask.cols, band_h);
        cv::Mat band = mask(band_rect);
        int nonzero = cv::countNonZero(band);
        double total = static_cast<double>(band.total());
        double black_ratio =
          total > 0.0 ? 1.0 - static_cast<double>(nonzero) / total : 0.0;

        if (black_ratio >= intersection_dark_ratio_threshold_) {
          intersection_active_ = true;
          intersection_end_time_ =
            now + rclcpp::Duration::from_seconds(intersection_turn_duration_);
          intersection_cooldown_until_ =
            now + rclcpp::Duration::from_seconds(intersection_cooldown_);

          RCLCPP_INFO(
            this->get_logger(),
            "Intersection probe triggered: black_ratio=%.2f band_h=%d",
            black_ratio, band_h);
        }
      }
    }
  }

  // ============================================================
  // 基础控制：黄色停车 > 普通巡线 > 丢线低速继续
  // ============================================================
  if (permanent_stop_) {
    current_state = TrackState::YELLOW_LINE_DETECTED;
    linear_speed = 0.0;
    yaw_rate = 0.0;
    publish_stop_cmd = true;
  } else if (yellow_line_stop_active_ &&
             since_yellow_detection < yellow_stop_duration_)
  {
    current_state = TrackState::YELLOW_LINE_DETECTED;
    linear_speed = 0.0;
    yaw_rate = 0.0;
    publish_stop_cmd = true;
    prev_err_valid_ = false;
    filtered_d_err_ = 0.0;
    g_curve_assist.speed_slew_initialized = false;
    dynamic_speed_planner_.reset();
  } else {
    if (yellow_line_stop_active_ &&
        since_yellow_detection >= yellow_stop_duration_)
    {
      yellow_line_stop_active_ = false;
      visual_finish_window_active_ = false;
      visual_finish_confirm_frames_ = 0;
      RCLCPP_INFO(
        this->get_logger(),
        "Yellow line stop duration ended. Resuming line following.");
    }

    if (result_opt && result_opt->line_detected) {
      const auto & result = *result_opt;
      last_detection_time_ = now;
      current_state = TrackState::TRACKING;

      double d_term = 0.0;
      if (kd_ > 0.0) {
        if (prev_err_valid_) {
          const double dt = (now - prev_err_time_).seconds();
          if (dt > 1e-3 && dt < 0.25) {
            const double raw_d = (result.error - prev_error_) / dt;
            filtered_d_err_ = 0.35 * raw_d + 0.65 * filtered_d_err_;
            d_term = kd_ * clamp(filtered_d_err_, -4.0, 4.0);
          }
        }
        prev_error_ = result.error;
        prev_err_time_ = now;
        prev_err_valid_ = true;
      }

      const bool map_mem_finish_bend =
        (enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_) &&
        odom_received_ &&
        (fork_map_memory_.snapshot().finish_zone_likelihood >= 0.25 ||
         fork_map_memory_.snapshot().segment == ForkSegment::FINISH_APPROACH);
      const bool post_y_curve_active =
        enable_post_yellow_curve_profile_ &&
        (yellow_line_detection_count_ >= post_yellow_curve_start_count_ || map_mem_finish_bend);
      if (post_y_curve_active && !post_yellow_curve_logged_) {
        post_yellow_curve_logged_ = true;
        RCLCPP_INFO(
          this->get_logger(),
          "[Post-Y%d CurveProfile] Activated (yellow=%d): kp=%.2f, sharp_thr=%.2f, "
          "sharp_v=%.2f, far=%.2f..%.2f",
          post_yellow_curve_start_count_, yellow_line_detection_count_,
          post_yellow_curve_kp_, post_yellow_sharp_curve_threshold_,
          post_yellow_sharp_curve_speed_, post_yellow_base_far_weight_,
          post_yellow_max_far_weight_);
      }

      const double eff_kp = post_y_curve_active ? post_yellow_curve_kp_ : kp_;
      const double yaw_cmd =
        clamp(-(eff_kp * result.error + d_term), -max_yaw_rate_, max_yaw_rate_);

      const double composite_err = std::abs(result.error);
      const double speed_scale =
        1.0 - speed_gain_damping_ * std::min(1.0, composite_err);
      double speed_cmd =
        clamp(target_speed_ * speed_scale, min_speed_, max_speed_);
      if (post_y_curve_active) {
        const double post_y_cruise_cap =
          std::max(post_yellow_sharp_curve_speed_ + 0.19, 0.42);
        speed_cmd = std::min(speed_cmd, post_y_cruise_cap);
      }

      // 连续弯辅助只改变“特殊路段”的速度上限。
      // 普通弯仍保持原来的 70/30 目标点和 PD 控制。
      if (this->get_parameter("enable_continuous_curve_assist").as_bool()) {
        const double reverse_curve_speed =
          std::max(0.0, this->get_parameter("reverse_curve_speed").as_double());
        const double sharp_curve_threshold = post_y_curve_active ?
          post_yellow_sharp_curve_threshold_ :
          std::max(0.0, this->get_parameter("sharp_curve_threshold").as_double());
        const double sharp_curve_speed = post_y_curve_active ?
          post_yellow_sharp_curve_speed_ :
          std::max(0.0, this->get_parameter("sharp_curve_speed").as_double());
        const bool smooth_curve_speed =
          this->get_parameter("enable_smooth_curve_speed").as_bool();

        if (smooth_curve_speed && sharp_curve_threshold > 0.05) {
          const double floor_speed = g_curve_assist.reverse_curve_active ?
            std::min(reverse_curve_speed, sharp_curve_speed) : sharp_curve_speed;
          const double taper_start = 0.55 * sharp_curve_threshold;
          const double t = clamp(
            (g_curve_assist.curve_level - taper_start) /
              std::max(0.04, sharp_curve_threshold - taper_start),
            0.0, 1.0);
          const double s_blend = 0.5 * (1.0 - std::cos(3.14159265358979323846 * t));
          const double cap_speed =
            target_speed_ + s_blend * (floor_speed - target_speed_);
          speed_cmd = std::min(speed_cmd, std::max(min_speed_, cap_speed));
        } else if (g_curve_assist.reverse_curve_active) {
          speed_cmd = std::min(speed_cmd, std::min(reverse_curve_speed, sharp_curve_speed));
        } else if (g_curve_assist.curve_level >= sharp_curve_threshold) {
          speed_cmd = std::min(speed_cmd, sharp_curve_speed);
        }
      }

      if (this->get_parameter("enable_smooth_curve_speed").as_bool()) {
        const double slew = std::max(
          0.3, this->get_parameter("curve_speed_slew_rate").as_double());
        if (g_curve_assist.speed_slew_initialized) {
          const double dt = clamp((now - g_curve_assist.last_speed_time).seconds(), 0.005, 0.15);
          const double max_up = slew * dt;
          const double max_down = 1.4 * slew * dt;
          speed_cmd = clamp(
            speed_cmd,
            g_curve_assist.last_speed_cmd - max_down,
            g_curve_assist.last_speed_cmd + max_up);
        }
        g_curve_assist.last_speed_cmd = speed_cmd;
        g_curve_assist.last_speed_time = now;
        g_curve_assist.speed_slew_initialized = true;
      } else {
        g_curve_assist.speed_slew_initialized = false;
      }

      if (enable_dynamic_speed_planner_) {
        DynamicSpeedInput sp_in;
        sp_in.now_sec = now.seconds();
        sp_in.base_target_speed_mps = target_speed_;
        sp_in.near_error = result.near_error;
        sp_in.far_error = result.far_error;
        sp_in.yaw_cmd_rps = yaw_cmd;
        sp_in.reverse_curve_active = g_curve_assist.reverse_curve_active;
        sp_in.map_valid = (active_track_map_snapshot_.map_type != TrackMapType::NONE);
        sp_in.map_speed_ratio = active_track_map_snapshot_.pre_slowdown_target_speed_ratio;
        sp_in.dist_to_next_landmark_m = active_track_map_snapshot_.dist_to_next_landmark_m;
        sp_in.next_landmark_target_speed_mps =
          active_track_map_snapshot_.next_landmark_target_speed_mps;
        sp_in.finish_zone_likelihood = active_track_map_snapshot_.finish_zone_likelihood;
        sp_in.dist_to_finish_m = active_track_map_snapshot_.dist_to_finish_m;
        const bool traj_owns_cones =
          enable_ground_cone_traj_planner_ && !ground_cone_traj_shadow_only_;
        if (traj_owns_cones) {
          const bool traj_active_now =
            (ground_cone_traj_planner_.phase() != ConeTrajPhase::IDLE) ||
            (ground_cone_traj_planner_.last_speed_cap_mps() > 0.0);
          const bool zone_line_active_now =
            red_last_was_zone_or_line_ && red_last_active_valid_ &&
            ((now - red_last_active_time_).seconds() <= 0.25);
          sp_in.cone_active = traj_active_now || zone_line_active_now;
          if (ground_cone_traj_planner_.last_speed_cap_mps() > 0.0) {
            sp_in.cone_speed_cap_mps = ground_cone_traj_planner_.last_speed_cap_mps();
          }
          if (zone_line_active_now && red_cone_entry_speed > 0.0) {
            sp_in.cone_speed_cap_mps =
              (sp_in.cone_speed_cap_mps > 0.0 && sp_in.cone_speed_cap_mps < 90.0) ?
              std::min(sp_in.cone_speed_cap_mps, red_cone_entry_speed) : red_cone_entry_speed;
          }
        } else {
          sp_in.cone_active =
            (red_committed_dir_ != 0) ||
            (red_last_active_valid_ && (now - red_last_active_time_).seconds() <= 0.25) ||
            (enable_ground_cone_avoidance_ &&
             ground_cone_last_logged_phase_ != GroundConePhase::IDLE);
          if (red_cone_entry_speed > 0.0) {
            sp_in.cone_speed_cap_mps = red_cone_entry_speed;
          }
        }
        sp_in.digit_slowdown_active =
          digit_slowdown_active_ &&
          ((now - digit_slowdown_time_).seconds() >= 0.0) &&
          ((now - digit_slowdown_time_).seconds() <= digit_slowdown_timeout_);
        sp_in.digit_speed_cap_override_mps = digit_approach_speed_cap_;

        const DynamicSpeedDecision sp_dec = dynamic_speed_planner_.step(sp_in);
        speed_cmd = sp_dec.speed_mps;
        if (post_y_curve_active) {
          const double post_y_cruise_cap =
            std::max(post_yellow_sharp_curve_speed_ + 0.19, 0.42);
          speed_cmd = std::min(speed_cmd, post_y_cruise_cap);
        }

        if (speed_planner_state_pub_) {
          char sbuf[256];
          std::snprintf(
            sbuf, sizeof(sbuf),
            "v=%.2f env=%.2f lim=%s boost=%d vmap=%.2f vcurv=%.2f vbrk=%.2f vobs=%.2f vdig=%.2f vfin=%.2f",
            sp_dec.speed_mps, sp_dec.raw_envelope_mps,
            speed_limiter_tag_name(sp_dec.active_limiter),
            sp_dec.exit_boost_active ? 1 : 0,
            sp_dec.v_map, sp_dec.v_curv, sp_dec.v_brake,
            sp_dec.v_obs, sp_dec.v_digit, sp_dec.v_finish);
          std_msgs::msg::String sp_msg;
          sp_msg.data = sbuf;
          speed_planner_state_pub_->publish(sp_msg);
        }

        if (sp_dec.active_limiter != speed_planner_last_logged_tag_ ||
            (now - speed_planner_last_log_time_).seconds() >= 0.50)
        {
          RCLCPP_INFO(
            this->get_logger(),
            "[SpeedPlan] v=%.2f (env=%.2f, lim=%s, boost=%d, map=%.2f, curv=%.2f, brk=%.2f)",
            sp_dec.speed_mps, sp_dec.raw_envelope_mps,
            speed_limiter_tag_name(sp_dec.active_limiter),
            sp_dec.exit_boost_active ? 1 : 0,
            sp_dec.v_map, sp_dec.v_curv, sp_dec.v_brake);
          speed_planner_last_logged_tag_ = sp_dec.active_limiter;
          speed_planner_last_log_time_ = now;
        }
      }

      linear_speed = speed_cmd;
      yaw_rate = yaw_cmd;
    } else {
      prev_err_valid_ = false;
      filtered_d_err_ = 0.0;
      g_curve_assist.speed_slew_initialized = false;
      const double since_detection =
        (now - last_detection_time_).seconds();

      // 丢线也不能停车。
      // 短时间沿用上一帧转向并低速前进；超过阈值只把状态标成 LOST，
      // 但仍保持最低前进速度，不发布 /cmd_vel_stop。
      current_state =
        since_detection >= line_lost_stop_time_ ?
        TrackState::LOST : last_state_;

      linear_speed = line_lost_forward_speed;
      yaw_rate =
        g_motion.valid ?
        clamp(
          g_motion.last_yaw * line_lost_yaw_hold_factor,
          -max_yaw_rate_,
          max_yaw_rate_) :
        0.0;

      publish_stop_cmd = false;
    }
  }

  // ============================================================
  // 模式仲裁：黄色停车 > 丁字路口并线(T-merge) > 红色避障 > 交叉口探针 > 普通巡线
  // ============================================================
  const bool yellow_stop_now =
    permanent_stop_ ||
    (yellow_line_stop_active_ && since_yellow_detection < yellow_stop_duration_);

  // 仅在正常行驶（已启动且非黄停）时发布不受预瞄漂移影响的稳定质心，供数字转向使用。
  if (!yellow_stop_now && result_opt && result_opt->line_detected &&
      frame_bgr.cols > 0 && frame_bgr.rows > 0)
  {
    const double norm_x = clamp(
      result_opt->centroid.x / static_cast<double>(frame_bgr.cols), 0.0, 1.0);
    const double norm_y = clamp(
      (static_cast<double>(result_opt->roi_top) + result_opt->centroid_ref_y) /
        static_cast<double>(frame_bgr.rows),
      0.0, 1.0);
    publish_centroid(norm_x, norm_y);
  }

  // ============================================================
  // 岔路内支路 ┤ 丁字路口安全并线（底部连通白路防白墙干扰 + 里程门控 + 优先于红障防抢占冲墙）
  // ============================================================
  bool tjunction_suppresses_red = false;
  if (tjunction_armed_ && tjunction_armed_yellow_count_ >= 0 && yellow_line_detection_count_ > tjunction_armed_yellow_count_) {
    tjunction_armed_ = false;
    tjunction_wall_confirm_ = 0;
  }
  if (enable_tjunction_merge_ && !yellow_stop_now &&
      (tjunction_active_ || (tjunction_armed_ && !tjunction_done_)) &&
      result_opt && !result_opt->road_mask.empty())
  {
    const cv::Mat & rmask = result_opt->road_mask;
    const int rh = rmask.rows;
    const int rw = rmask.cols;

    // 仅保留与 ROI 底部连通的白色道路连通域，彻底免疫蓝垫后方房间白墙/窗户反光！
    cv::Mat labels;
    const int num_labels = cv::connectedComponents(rmask, labels, 8, CV_32S);
    std::vector<unsigned char> keep_label(static_cast<size_t>(std::max(1, num_labels)), 0);
    const int seed_y0 = std::max(0, rh - 10);
    for (int y = seed_y0; y < rh; ++y) {
      const int * lptr = labels.ptr<int>(y);
      for (int x = 0; x < rw; ++x) {
        const int lbl = lptr[x];
        if (lbl > 0 && lbl < num_labels) {
          keep_label[static_cast<size_t>(lbl)] = 1;
        }
      }
    }
    cv::Mat bot_mask = cv::Mat::zeros(rh, rw, CV_8UC1);
    for (int y = 0; y < rh; ++y) {
      const int * lptr = labels.ptr<int>(y);
      unsigned char * bptr = bot_mask.ptr<unsigned char>(y);
      for (int x = 0; x < rw; ++x) {
        const int lbl = lptr[x];
        if (lbl > 0 && lbl < num_labels && keep_label[static_cast<size_t>(lbl)]) {
          bptr[x] = 255;
        }
      }
    }

    const int uc_y0 = static_cast<int>(rh * 0.05);
    const int uc_y1 = static_cast<int>(rh * 0.40);
    const int uc_x0 = static_cast<int>(rw * 0.25);
    const int uc_x1 = static_cast<int>(rw * 0.75);
    const cv::Mat upper_center = bot_mask(cv::Rect(
      uc_x0, uc_y0, std::max(1, uc_x1 - uc_x0), std::max(1, uc_y1 - uc_y0)));
    const double bot_upper_road =
      static_cast<double>(cv::countNonZero(upper_center)) /
      std::max(1.0, static_cast<double>(upper_center.total()));

    if (tjunction_active_) {
      const double elapsed = (now - tjunction_start_time_).seconds();
      const double toward_branch_error =
        (tjunction_merge_direction_ < 0) ? result_opt->error : -result_opt->error;
      const double turned_deg = tjunction_start_yaw_valid_ ?
        ((odom_unwrapped_yaw_rad_ - tjunction_start_yaw_rad_) * 57.29577951308232 *
         static_cast<double>(tjunction_merge_direction_)) :
        0.0;
      const bool lane_centered_exit =
        tjunction_adaptive_handoff_ &&
        (tjunction_start_yaw_valid_ ? (turned_deg >= 36.0) : (elapsed >= 0.78)) &&
        bot_upper_road >= 0.30 &&
        result_opt->line_detected &&
        result_opt->narrow_lane_visible &&
        toward_branch_error <= 0.03;
      const bool yaw_cap_exit =
        tjunction_start_yaw_valid_ && (turned_deg >= 54.0);
      const bool primary_aligned_exit = tjunction_start_yaw_valid_ ?
        (turned_deg >= 43.0 && bot_upper_road >= tjunction_exit_upper_road_min_) :
        (elapsed >= tjunction_min_duration_ && bot_upper_road >= tjunction_exit_upper_road_min_);
      const bool visual_aligned =
        primary_aligned_exit || lane_centered_exit || yaw_cap_exit;
      const bool timed_out = elapsed >= tjunction_max_duration_;

      // Clear any mid-turn legacy red latch every tick during T-merge so side-swept red obstacles cannot poison handoff.
      red_committed_dir_ = 0;
      red_left_votes_ = 0;
      red_right_votes_ = 0;
      red_clear_frames_ = 0;

      if (visual_aligned || timed_out) {
        tjunction_active_ = false;
        tjunction_armed_ = false;
        tjunction_done_ = true;
        tjunction_completed_this_tick = true;
        tjunction_wall_confirm_ = 0;
        ground_cone_avoidance_.reset();
        ground_cone_last_logged_phase_ = GroundConePhase::IDLE;
        ground_corridor_tracker_.reset();
        ground_cone_traj_planner_.reset();
        ground_cone_traj_last_phase_ = ConeTrajPhase::IDLE;
        RCLCPP_INFO(
          this->get_logger(),
          "[T-merge] Completed in %.2fs (dyaw=%.1fdeg, bot_upper_road=%.2f, yaw_cap=%d, lane_center=%d). Handing back to closed-loop.",
          elapsed, turned_deg, bot_upper_road, yaw_cap_exit ? 1 : 0, lane_centered_exit ? 1 : 0);
      } else {
        double yaw_scale = 1.0;
        if (tjunction_adaptive_handoff_) {
          if (tjunction_start_yaw_valid_) {
            if (turned_deg >= 25.0) {
              const double align_t = clamp((turned_deg - 25.0) / 18.0, 0.0, 1.0);
              yaw_scale = 1.0 - 0.60 * align_t;
            }
          } else if (elapsed >= 0.70 && bot_upper_road >= 0.30) {
            const double span = std::max(0.08, tjunction_exit_upper_road_min_ - 0.30);
            const double align_t = clamp((bot_upper_road - 0.30) / span, 0.0, 1.0);
            yaw_scale = 1.0 - 0.40 * align_t;
          }
        }
        linear_speed = tjunction_merge_speed_;
        yaw_rate = clamp(
          static_cast<double>(tjunction_merge_direction_) * tjunction_merge_yaw_ * yaw_scale,
          -max_yaw_rate_, max_yaw_rate_);
        current_state = TrackState::TRACKING;
        publish_avoid_cmd = true;
        tjunction_suppresses_red = true;
      }
    } else if (tjunction_armed_ && !tjunction_done_) {
      // 脱离岔口 2 后的真实行驶里程 / 时间门控（彻底屏蔽岔口 2 Y 型分岔 0.05s 误触发）
      const double post_dist = odom_total_dist_m_ - tjunction_arm_dist_m_;
      const double post_time = (now - tjunction_last_det_time_).seconds();
      if (odom_received_ && tjunction_max_arm_dist_ > 0.0 && post_dist > tjunction_max_arm_dist_) {
        tjunction_armed_ = false;
        tjunction_wall_confirm_ = 0;
        RCLCPP_INFO(
          this->get_logger(),
          "[T-merge] Disarmed: post_dist=%.2fm > max_arm_dist=%.2fm (likely outer branch).",
          post_dist, tjunction_max_arm_dist_);
      }
      const bool travel_ready = tjunction_armed_ && (odom_received_ ?
        (post_dist >= tjunction_min_arm_dist_) :
        (post_time >= tjunction_min_arm_time_));

      if (!tjunction_adaptive_handoff_) {
        const bool suppress_red_approach = odom_received_ ?
          (post_dist >= 0.30) :
          (post_time >= 1.0);
        if (suppress_red_approach) {
          tjunction_suppresses_red = true;
        }
      }

      if (travel_ready) {
        const int bot_start = static_cast<int>(rh * 0.20);
        int full_rows = 0;
        int first_full_row = -1;
        for (int y = bot_start; y < rh; ++y) {
          const int white_cnt = cv::countNonZero(bot_mask.row(y));
          if (static_cast<double>(white_cnt) >= static_cast<double>(rw) * 0.78) {
            if (first_full_row < 0) {
              first_full_row = y;
            }
            full_rows++;
          }
        }

        // 顶部暗带判定（取 ROI 顶部 0..18% 的全宽区域），对 ±20° 斜角接近丁字墙完全免疫；
        // 旧版在 first_full_row 上方紧贴切矩形，只要车身斜 5° 就会把倾斜白路切进矩形导致 bot_top_dark 掉到 0.52 漏触发。
        const int top_strip_h = std::max(8, static_cast<int>(rh * 0.18));
        const cv::Mat top_strip = bot_mask(cv::Rect(0, 0, rw, std::min(top_strip_h, rh)));
        const double top_strip_dark = 1.0 - static_cast<double>(cv::countNonZero(top_strip)) /
          std::max(1.0, static_cast<double>(top_strip.total()));

        double bot_top_dark = top_strip_dark;
        if (first_full_row > 8) {
          const int wall_h = std::min(first_full_row, std::max(12, static_cast<int>(rh * 0.25)));
          const int wall_y0 = std::max(0, first_full_row - wall_h);
          const cv::Mat wall_band = bot_mask(cv::Rect(0, wall_y0, rw, first_full_row - wall_y0));
          const double local_dark = 1.0 - static_cast<double>(cv::countNonZero(wall_band)) /
            std::max(1.0, static_cast<double>(wall_band.total()));
          bot_top_dark = std::max(top_strip_dark, local_dark);
        }

        // 在自适应模式下，仅当真实看到 T 墙轮廓时抑制反推，其余直道阶段保留全向红区避让能力。
        if (tjunction_adaptive_handoff_ &&
            full_rows >= std::max(60, tjunction_min_full_rows_ - 40) &&
            bot_top_dark >= std::max(0.68, tjunction_top_dark_min_ - 0.16))
        {
          tjunction_suppresses_red = true;
        }
        // 真实 ┤ 丁字墙特征：底部满宽横贯 + 顶部暗墙封顶 + 前方无直行道路；
        // 并增加近墙兜底（墙体压低导致 full_rows 自然收缩，防止绝不漏触发）。
        const bool standard_twall =
          (full_rows >= tjunction_min_full_rows_ &&
           bot_top_dark >= tjunction_top_dark_min_ &&
           bot_upper_road <= tjunction_upper_road_max_);
        const bool close_wall_failsafe =
          (full_rows >= 65 &&
           bot_top_dark >= 0.92 &&
           bot_upper_road <= 0.22);
        if (standard_twall || close_wall_failsafe)
        {
          tjunction_wall_confirm_++;
          // 在确认 T 墙期间禁止右侧红禁行区把车向左推过黑墙！
          tjunction_suppresses_red = true;
          if (tjunction_wall_confirm_ >= tjunction_confirm_frames_) {
            tjunction_active_ = true;
            tjunction_triggered_this_tick = true;
            tjunction_start_time_ = now;
            tjunction_start_yaw_valid_ = odom_received_;
            tjunction_start_yaw_rad_ = odom_unwrapped_yaw_rad_;
            red_committed_dir_ = 0;
            linear_speed = tjunction_merge_speed_;
            yaw_rate = clamp(
              static_cast<double>(tjunction_merge_direction_) * tjunction_merge_yaw_,
              -max_yaw_rate_, max_yaw_rate_);
            current_state = TrackState::TRACKING;
            publish_avoid_cmd = true;
            RCLCPP_INFO(
              this->get_logger(),
              "[T-merge] Horizontal T-wall confirmed (full_rows=%d, top_dark=%.2f, upper=%.2f, dist=%.2fm). "
              "Merging %s at v=%.2f, w=%.2f.",
              full_rows, bot_top_dark, bot_upper_road, post_dist,
              tjunction_merge_direction_ < 0 ? "RIGHT" : "LEFT",
              linear_speed, yaw_rate);
          }
        } else {
          tjunction_wall_confirm_ = std::max(0, tjunction_wall_confirm_ - 1);
        }
      }
    }
  }

  if (!yellow_stop_now && !tjunction_active_ && intersection_active_) {
    if (now <= intersection_end_time_) {
      linear_speed = intersection_turn_speed_;
      yaw_rate = clamp(intersection_turn_yaw_rate_, -max_yaw_rate_, max_yaw_rate_);
      current_state = TrackState::TRACKING;
    } else {
      intersection_active_ = false;
    }
  }

  line_follower::RedLatAccelConfig red_lat_cfg;
  red_lat_cfg.max_yaw_rate = max_yaw_rate_;
  red_lat_cfg.red_avoid_max_yaw_rate = std::max(
    0.2, this->get_parameter("red_avoid_max_yaw_rate").as_double());
  red_lat_cfg.max_lat_accel = std::max(
    0.0, this->get_parameter("red_avoid_max_lat_accel").as_double());
  red_lat_cfg.highspeed_slew_ref_speed = std::max(
    0.0, this->get_parameter("red_avoid_highspeed_slew_ref_speed").as_double());
  const double red_odom_age =
    odom_received_ ? (now - odom_receive_time_).seconds() : 1e9;
  const bool red_odom_fresh =
    odom_received_ && red_odom_age >= 0.0 && red_odom_age <= 0.25;
  const double red_v_eff = line_follower::compute_effective_speed(
    linear_speed, odom_linear_speed_, red_odom_fresh);

  if (!yellow_stop_now && !tjunction_active_) {
    const bool digit_slowdown_fresh =
      digit_slowdown_active_ &&
      ((now - digit_slowdown_time_).seconds() >= 0.0) &&
      ((now - digit_slowdown_time_).seconds() <= digit_slowdown_timeout_);
    if (digit_approach_speed_cap_ > 0.0 && digit_slowdown_fresh &&
        linear_speed > digit_approach_speed_cap_)
    {
      linear_speed = digit_approach_speed_cap_;
    }

    const bool tmerge_approach_window =
      enable_tjunction_merge_ && tjunction_armed_ && !tjunction_done_ &&
      tjunction_approach_speed_cap_ > 0.0 &&
      ((odom_received_ &&
        (odom_total_dist_m_ - tjunction_arm_dist_m_) >= std::max(0.35, tjunction_min_arm_dist_ - 0.30)) ||
       ((enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_) &&
        odom_received_ &&
        fork_map_memory_.snapshot().segment == ForkSegment::INNER_APPROACH_T &&
        fork_map_memory_.snapshot().pre_slowdown_advisory));
    if (tmerge_approach_window && linear_speed > tjunction_approach_speed_cap_) {
      linear_speed = tjunction_approach_speed_cap_;
    }
  }

  bool soft_cone_avoid_applied = false;
  const double pre_avoid_nominal_speed = linear_speed;
  const double pre_avoid_nominal_yaw = yaw_rate;
  const bool ground_traj_active_override =
    enable_ground_cone_traj_planner_ && !ground_cone_traj_shadow_only_;
  const bool ground_owns_solid_cone =
    ((enable_ground_cone_avoidance_ && !ground_cone_shadow_only_) ||
     ground_traj_active_override) &&
    g_red_avoid.valid && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line;

  if (!yellow_stop_now && !tjunction_active_ && !tjunction_completed_this_tick &&
      soft_red_enabled && !ground_owns_solid_cone)
  {
    // 若正在确认 T 墙且红障企图往逆行/撞墙侧推，抑制该反向避障
    const bool blocked_by_tmerge =
      tjunction_suppresses_red &&
      (soft_red_yaw_bias * static_cast<double>(tjunction_merge_direction_) < 0.0);

    if (soft_red_active && !blocked_by_tmerge) {
      const double bottom_ratio =
        clamp(g_red_avoid.bottom_ratio, 0.0, 1.0);
      const double eff_near = clamp(g_red_avoid.effective_near_ratio, 0.0, 0.95);
      const double risk_denominator =
        std::max(1e-3, red_very_close_ratio - eff_near);

      const double risk =
        clamp((bottom_ratio - eff_near) / risk_denominator, 0.0, 1.0);
      g_red_avoid.risk = risk;

      const double repulsion_gain =
        std::max(0.0, this->get_parameter("red_repulsion_gain").as_double());
      const double lane_keep_min_factor =
        clamp(this->get_parameter("red_lane_keep_min_factor").as_double(), 0.0, 1.0);

      const bool red_on_left = soft_red_yaw_bias < 0.0;

      double repulsion_strength =
        std::abs(soft_red_yaw_bias) * (1.0 + repulsion_gain * risk);
      if (!passable_gap_enabled && red_enable_intrusion_scaling && !g_red_avoid.is_red_line) {
        repulsion_strength *= std::pow(clamp(red_intrusion_factor, 0.0, 1.0), 0.75);
      }
      if (enable_red_predictive_speed_ && !g_red_avoid.is_red_line &&
          !g_red_avoid.is_red_zone && red_intrusion_factor > 0.15)
      {
        repulsion_strength *= (1.0 + 0.25 * (1.0 - risk));
      }

      if (g_curve_assist.reverse_curve_active) {
        const double curve_bias_limit =
          clamp(this->get_parameter("red_soft_curve_yaw_limit").as_double(), 0.0, max_yaw_rate_);
        const double dynamic_limit =
          curve_bias_limit + risk * (max_yaw_rate_ - curve_bias_limit);
        repulsion_strength = std::min(repulsion_strength, dynamic_limit);
      }

      const double lane_keep_factor =
        1.0 - (1.0 - lane_keep_min_factor) * risk;

      const double edge_guard_start = clamp(
        this->get_parameter("red_edge_guard_start_error").as_double(), 0.0, 0.9);
      const double edge_guard_full = clamp(
        this->get_parameter("red_edge_guard_full_error").as_double(),
        edge_guard_start + 0.02, 1.0);
      const double edge_guard_min_rep = clamp(
        this->get_parameter("red_edge_guard_min_repulsion").as_double(), 0.0, 1.0);
      const double line_err =
        (result_opt && result_opt->line_detected) ? result_opt->error : 0.0;
      const double edge_err =
        red_on_left ? std::max(0.0, -line_err) : std::max(0.0, line_err);
      const double edge_guard = clamp(
        (edge_err - edge_guard_start) / (edge_guard_full - edge_guard_start),
        0.0, 1.0);

      // 极近距离保留最低斥力下限，避免贴锥前完全撤力导致撞锥
      const double min_keep = (bottom_ratio >= red_very_close_ratio) ? edge_guard_min_rep : 0.0;
      repulsion_strength *= std::max(min_keep, 1.0 - edge_guard);
      const double effective_lane_keep_factor =
        lane_keep_factor + (1.0 - lane_keep_factor) * edge_guard;

      const double chosen_gl =
        red_on_left ? g_red_avoid.gap_right_l : g_red_avoid.gap_left_l;
      const double chosen_gr =
        red_on_left ? g_red_avoid.gap_right_r : g_red_avoid.gap_left_r;
      const double chosen_gw =
        red_on_left ? g_red_avoid.w_right_px : g_red_avoid.w_left_px;

      if (passable_gap_enabled && !g_red_avoid.is_red_line && chosen_gw >= 35.0) {
        const double rw = std::max(1.0, static_cast<double>(frame_bgr.cols));
        const double half_w = 0.5 * rw;
        const double normal_x = (result_opt && result_opt->line_detected) ?
          static_cast<double>(result_opt->centroid.x) : half_w;
        const double cone_margin_ratio = clamp(
          this->get_parameter("passable_gap_cone_margin_ratio").as_double(), 0.10, 0.35);
        const double gap_target_x = line_follower::compute_passable_gap_target_x(
          chosen_gl, chosen_gr, normal_x, rw, g_red_avoid.is_red_zone, cone_margin_ratio);
        yaw_rate = line_follower::compute_passable_gap_yaw(
          gap_target_x, rw, kp_, g_red_avoid.is_red_zone, red_on_left,
          bottom_ratio, max_yaw_rate_);
        if (red_lat_cfg.max_lat_accel > 0.0 || red_lat_cfg.red_avoid_max_yaw_rate < max_yaw_rate_) {
          const double red_max_yaw =
            line_follower::compute_red_avoid_yaw_cap(red_lat_cfg, red_v_eff);
          yaw_rate = clamp(yaw_rate, -red_max_yaw, red_max_yaw);
        }
      } else {
        if (red_on_left) {
          if (yaw_rate > 0.0) {
            yaw_rate = yaw_rate * effective_lane_keep_factor - repulsion_strength;
          } else {
            yaw_rate = std::min(yaw_rate, -repulsion_strength);
          }
        } else {
          if (yaw_rate < 0.0) {
            yaw_rate = yaw_rate * effective_lane_keep_factor + repulsion_strength;
          } else {
            yaw_rate = std::max(yaw_rate, repulsion_strength);
          }
        }
        if (passable_gap_enabled) {
          if (red_on_left && edge_err >= 0.30) {
            yaw_rate = std::max(yaw_rate, -0.50);
          } else if (!red_on_left && edge_err >= 0.30) {
            yaw_rate = std::min(yaw_rate, 0.50);
          }
          const double avoid_cap = std::min(1.05, max_yaw_rate_);
          yaw_rate = clamp(yaw_rate, -avoid_cap, avoid_cap);
        } else {
          const double base_return_limit = std::max(
            0.05,
            this->get_parameter(
              g_red_avoid.is_red_zone ? "red_zone_return_yaw_limit" : "red_cone_return_yaw_limit"
            ).as_double());
          const double close_no_ret_ratio = clamp(
            this->get_parameter("red_cone_close_no_return_ratio").as_double(), 0.20, 1.0);
          const bool close_suppress_excess =
            this->get_parameter("red_close_suppress_excess_edge").as_bool();
          double cone_return_limit = base_return_limit;
          if (!g_red_avoid.is_red_zone && !g_red_avoid.is_red_line && close_no_ret_ratio < 0.99) {
            const double near_start = g_red_avoid.effective_near_ratio;
            const double span = std::max(0.05, close_no_ret_ratio - near_start);
            const double close_t = clamp((bottom_ratio - near_start) / span, 0.0, 1.0);
            cone_return_limit = base_return_limit * (1.0 - close_t);
          }
          if (cone_return_limit < max_yaw_rate_) {
            const double excess_edge =
              (close_suppress_excess && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line &&
               bottom_ratio >= red_very_close_ratio) ?
              0.0 :
              clamp((edge_err - edge_guard_full) / 0.15, 0.0, 1.0);
            const double eff_return_limit =
              cone_return_limit + excess_edge * (max_yaw_rate_ - cone_return_limit);
            if (red_on_left) {
              yaw_rate = std::min(yaw_rate, eff_return_limit);
            } else {
              yaw_rate = std::max(yaw_rate, -eff_return_limit);
            }
          }
          const double red_max_yaw =
            line_follower::compute_red_avoid_yaw_cap(red_lat_cfg, red_v_eff);
          yaw_rate = clamp(yaw_rate, -red_max_yaw, red_max_yaw);
        }
      }

      const double red_base_speed =
        g_red_avoid.is_red_line ?
        std::max(0.0, this->get_parameter("red_line_speed").as_double()) :
        red_soft_speed;

      double safe_speed =
        std::max(red_min_forward_speed, red_base_speed * (1.0 - 0.60 * risk));
      if (passable_gap_enabled && !g_red_avoid.is_red_line) {
        if (g_red_avoid.is_red_zone) {
          safe_speed = std::max(0.18, red_base_speed * (1.0 - 0.20 * risk));
        } else {
          safe_speed = std::max(0.14, red_base_speed * (1.0 - 0.38 * risk));
        }
      } else if (enable_red_predictive_speed_ && !passable_gap_enabled && !g_red_avoid.is_red_line) {
        const double yaw_need = std::max(0.35, std::abs(yaw_rate));
        const double v_lat = red_predictive_max_lat_accel_ / yaw_need;
        const double intrusion_load = clamp(red_intrusion_factor, 0.0, 1.0) * risk;
        const double v_risk = red_base_speed * (1.0 - 0.32 * intrusion_load);
        safe_speed = std::max(red_min_forward_speed, std::min(v_lat, v_risk));
      }

      linear_speed =
        std::max(red_min_forward_speed, std::min(linear_speed, safe_speed));

      g_red_avoid.very_close = bottom_ratio >= red_very_close_ratio;
      current_state = TrackState::TRACKING;
      publish_avoid_cmd = true;
      soft_cone_avoid_applied = !g_red_avoid.is_red_line && !g_red_avoid.is_red_zone;
      red_last_active_valid_ = true;
      red_last_was_zone_or_line_ = (g_red_avoid.is_red_zone || g_red_avoid.is_red_line);
      red_last_active_time_ = now;
    } else if (cone_entry_preview && !blocked_by_tmerge) {
      // Apply a small, progressive steering bias while the confirmed cone is
      // still outside the close-range trigger.
      const bool red_on_left = soft_red_yaw_bias < 0.0;
      const double preview_strength = std::abs(soft_red_yaw_bias);
      const double lane_keep = 0.82;
      if (red_on_left) {
        yaw_rate = (yaw_rate > 0.0) ?
          yaw_rate * lane_keep - preview_strength : std::min(yaw_rate, -preview_strength);
      } else {
        yaw_rate = (yaw_rate < 0.0) ?
          yaw_rate * lane_keep + preview_strength : std::max(yaw_rate, preview_strength);
      }

      const double entry_speed = std::max(red_min_forward_speed, red_cone_entry_speed);
      const double speed_blend = clamp((cone_entry_preview_progress - 0.35) / 0.65, 0.0, 1.0);
      if (red_cone_entry_speed > 0.0 && speed_blend > 0.0) {
        const double preview_speed_cap =
          linear_speed + speed_blend * (entry_speed - linear_speed);
        linear_speed = std::max(red_min_forward_speed, std::min(linear_speed, preview_speed_cap));
      }

      current_state = TrackState::TRACKING;
      publish_avoid_cmd = true;
      soft_cone_avoid_applied = true;
      red_last_active_valid_ = true;
      red_last_was_zone_or_line_ = (g_red_avoid.is_red_zone || g_red_avoid.is_red_line);
      red_last_active_time_ = now;
    }
  } else if (!yellow_stop_now && !tjunction_active_ && red_turning_ && now < red_turn_end_time_) {
    linear_speed = std::max(red_min_forward_speed, red_turn_linear_);
    yaw_rate = red_turn_yaw_cmd_;
    current_state = TrackState::TRACKING;
    publish_avoid_cmd = true;
  } else if (red_turning_ && now >= red_turn_end_time_) {
    red_turning_ = false;
  }

  const double red_yaw_slew = std::max(
    0.0, this->get_parameter("red_avoid_yaw_slew_rate").as_double());
  const double red_release_hold = std::max(
    0.0, this->get_parameter("red_avoid_release_hold_sec").as_double());
  const bool use_red_slew = red_yaw_slew > 0.0 && !yellow_stop_now && !tjunction_active_ &&
    current_state == TrackState::TRACKING && result_opt && result_opt->line_detected;
  if (use_red_slew) {
    const bool in_red_window =
      soft_red_active || cone_entry_preview ||
      (red_last_active_valid_ &&
       (now - red_last_active_time_).seconds() <= red_release_hold);
    if (in_red_window && red_slew_initialized_) {
      const double dt = clamp((now - red_slew_last_time_).seconds(), 0.005, 0.10);
      const double eff_red_yaw_slew = line_follower::compute_red_avoid_slew_rate(
        red_yaw_slew, red_lat_cfg, red_v_eff);
      const double max_delta = eff_red_yaw_slew * dt;
      yaw_rate = clamp(
        yaw_rate,
        red_slew_last_yaw_ - max_delta,
        red_slew_last_yaw_ + max_delta);
    }
  }
  if (soft_cone_avoid_applied && red_cone_max_curvature > 0.0) {
    yaw_rate = line_follower::limit_red_cone_curvature(
      yaw_rate, linear_speed, red_cone_max_curvature);
  }
  if (use_red_slew) {
    red_slew_last_yaw_ = yaw_rate;
    red_slew_last_time_ = now;
    red_slew_initialized_ = true;
  } else {
    red_slew_initialized_ = false;
  }

  const bool ground_zone_or_line_busy =
    (soft_red_active && g_red_avoid.valid &&
     (g_red_avoid.is_red_zone || g_red_avoid.is_red_line)) ||
    red_turning_;
  if (enable_ground_cone_avoidance_ && !ground_traj_active_override &&
      !yellow_stop_now && !tjunction_active_ &&
      !tjunction_completed_this_tick && !ground_zone_or_line_busy)
  {
    GroundConeInput gci;
    gci.now_sec = now.seconds();
    gci.cone_seen =
      g_red_avoid.valid && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line;
    gci.cone_u = g_red_avoid.bottom_img.x;
    gci.cone_v = g_red_avoid.bottom_img.y;
    gci.cone_left_u = g_red_avoid.cone_base_left_u;
    gci.cone_right_u = g_red_avoid.cone_base_right_u;
    gci.road_edges_valid = g_red_avoid.road_edges_valid;
    gci.road_left_u = g_red_avoid.road_left_u;
    gci.road_right_u = g_red_avoid.road_right_u;
    gci.road_left_bounded = g_red_avoid.road_left_bounded;
    gci.road_right_bounded = g_red_avoid.road_right_bounded;
    gci.odom_valid = red_odom_fresh;
    gci.odom_x_m = odom_x_m_;
    gci.odom_y_m = odom_y_m_;
    gci.odom_yaw_rad = odom_unwrapped_yaw_rad_;
    gci.odom_speed_mps = odom_linear_speed_;
    gci.nominal_speed_mps = pre_avoid_nominal_speed;
    gci.nominal_yaw_rps = pre_avoid_nominal_yaw;
    gci.line_target_valid = result_opt && result_opt->line_detected;
    gci.line_target_u =
      gci.line_target_valid ? static_cast<double>(result_opt->centroid.x) :
                              0.5 * static_cast<double>(frame_bgr.cols);

    const GroundConeDecision gc_dec = ground_cone_avoidance_.step(gci);
    if (!ground_cone_shadow_only_) {
      if (gc_dec.override_control) {
        linear_speed = gc_dec.speed;
        yaw_rate = gc_dec.yaw;
        current_state = TrackState::TRACKING;
        publish_avoid_cmd = true;
      } else if (soft_red_active || cone_entry_preview || publish_avoid_cmd) {
        // Active GroundConeAvoidance owns non-zone/non-line cones; do not let legacy soft-red
        // or cone_entry_preview override nominal line following when GroundCone lets nominal pass.
        linear_speed = pre_avoid_nominal_speed;
        yaw_rate = pre_avoid_nominal_yaw;
        publish_avoid_cmd = false;
      }
    }

    if (ground_cone_state_pub_ &&
        (gc_dec.phase != GroundConePhase::IDLE ||
         ground_cone_last_logged_phase_ != GroundConePhase::IDLE))
    {
      char gbuf[384];
      std::snprintf(
        gbuf, sizeof(gbuf),
        "mode=%s phase=%s side=%d ovr=%d x=%.2f y=%.2f r=%.3f lg=%.2f rg=%.2f "
        "req=%.2f m=%.2f v=%.2f w=%.2f xrel=%.2f reason=%s",
        ground_cone_shadow_only_ ? "SHADOW" : "ACTIVE",
        ground_phase_name(gc_dec.phase), gc_dec.side, gc_dec.override_control ? 1 : 0,
        gc_dec.cone_x_m, gc_dec.cone_y_m, gc_dec.cone_r_m,
        gc_dec.left_gap_m, gc_dec.right_gap_m, gc_dec.req_width_m, gc_dec.chosen_margin_m,
        gc_dec.speed, gc_dec.yaw, gc_dec.rear_rel_x_m, gc_dec.reason);
      std_msgs::msg::String gc_msg;
      gc_msg.data = gbuf;
      ground_cone_state_pub_->publish(gc_msg);
    }

    const bool phase_changed = (gc_dec.phase != ground_cone_last_logged_phase_);
    const bool active_heartbeat =
      (gc_dec.phase != GroundConePhase::IDLE) &&
      ((now - ground_cone_last_log_time_).seconds() >= 0.40);
    if (phase_changed || active_heartbeat) {
      RCLCPP_INFO(
        this->get_logger(),
        "[%s] phase=%s side=%d ovr=%d x=%.2fm y=%.2fm lg=%.2fm rg=%.2fm m=%.2fm v=%.2f w=%.2f (%s)",
        ground_cone_shadow_only_ ? "GroundCone Shadow" : "GroundCone",
        ground_phase_name(gc_dec.phase), gc_dec.side, gc_dec.override_control ? 1 : 0,
        gc_dec.cone_x_m, gc_dec.cone_y_m, gc_dec.left_gap_m, gc_dec.right_gap_m,
        gc_dec.chosen_margin_m, gc_dec.speed, gc_dec.yaw, gc_dec.reason);
      ground_cone_last_logged_phase_ = gc_dec.phase;
      ground_cone_last_log_time_ = now;
    }
  } else if (enable_ground_cone_avoidance_ &&
             (yellow_stop_now || tjunction_active_ || tjunction_completed_this_tick ||
              ground_zone_or_line_busy))
  {
    ground_cone_avoidance_.reset();
    ground_cone_last_logged_phase_ = GroundConePhase::IDLE;
    ground_corridor_tracker_.reset();
    ground_cone_traj_planner_.reset();
    ground_cone_traj_last_phase_ = ConeTrajPhase::IDLE;
  }

  // ============================================================
  // 多截面地面走廊 + 阿克曼整车轨迹规划避锥（独立开关 enable_ground_cone_traj_planner，默认 false）
  // ============================================================
  if (enable_ground_cone_traj_planner_) {
    if (yellow_stop_now || tjunction_active_ || tjunction_completed_this_tick ||
        ground_zone_or_line_busy)
    {
      ground_corridor_tracker_.reset();
      ground_cone_traj_planner_.reset();
      ground_cone_traj_last_phase_ = ConeTrajPhase::IDLE;
    } else {
      std::array<RawRoadSlice, 7> raw_slices{};
      size_t n_raw_slices = 0U;
      const bool need_full_depth_corridor =
        (g_red_avoid.valid && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line) ||
        (ground_cone_traj_planner_.phase() != ConeTrajPhase::IDLE);

      if (!need_full_depth_corridor) {
        // Fast idle warm-up: reuse already-computed result_opt->road_mask (zero extra blur/HSV/morph)
        if (result_opt && !result_opt->road_mask.empty()) {
          const cv::Mat & rmask = result_opt->road_mask;
          const int rh = rmask.rows;
          const int rw = rmask.cols;
          const int roi_top = result_opt->roi_top;
          static constexpr std::array<double, 3> kIdleFracY = {0.78, 0.50, 0.22};
          double track_cx = result_opt->line_detected ?
            static_cast<double>(result_opt->centroid.x) : (0.5 * static_cast<double>(rw));
          std::vector<int> col_cnt(static_cast<size_t>(rw), 0);
          for (size_t si = 0U; si < kIdleFracY.size(); ++si) {
            const int cy = std::clamp(static_cast<int>(rh * kIdleFracY[si]), 2, std::max(2, rh - 3));
            const int y0 = std::max(0, cy - 2);
            const int y1 = std::min(rh, cy + 3);
            std::fill(col_cnt.begin(), col_cnt.end(), 0);
            for (int y = y0; y < y1; ++y) {
              const uint8_t * ptr = rmask.ptr<uint8_t>(y);
              for (int x = 0; x < rw; ++x) {
                if (ptr[x] > 0) col_cnt[static_cast<size_t>(x)]++;
              }
            }
            int best_l = -1, best_r = -1;
            double best_dist = 1e9;
            int run_l = -1;
            for (int x = 0; x <= rw; ++x) {
              const bool ok = (x < rw) && (col_cnt[static_cast<size_t>(x)] >= 2);
              if (ok && run_l < 0) {
                run_l = x;
              } else if (!ok && run_l >= 0) {
                const int run_r = x - 1;
                if (run_r - run_l >= 18) {
                  const double rcx = 0.5 * static_cast<double>(run_l + run_r);
                  const double d = std::abs(rcx - track_cx);
                  if (d < best_dist) {
                    best_dist = d;
                    best_l = run_l;
                    best_r = run_r;
                  }
                }
                run_l = -1;
              }
            }
            if (best_l >= 0 && best_dist <= 0.35 * static_cast<double>(rw)) {
              RawRoadSlice sl;
              sl.valid = true;
              sl.v_img = static_cast<double>(roi_top + cy);
              sl.left_u = static_cast<double>(best_l);
              sl.right_u = static_cast<double>(best_r);
              sl.left_bounded = (best_l > 12);
              sl.right_bounded = (best_r < rw - 13);
              if (sl.left_bounded || sl.right_bounded) {
                raw_slices[n_raw_slices++] = sl;
              }
              track_cx = 0.5 * static_cast<double>(best_l + best_r);
            }
          }
        }
      } else if (!frame_bgr.empty() && frame_bgr.rows >= 120 && frame_bgr.cols >= 80) {
        // Active cone-visible path: 7 thin 5px horizontal bands (35 rows total, 1 HSV pass per band, zero morph/blur)
        const int fh = frame_bgr.rows;
        const int rw = frame_bgr.cols;
        const double v_scale = static_cast<double>(fh) / 480.0;
        const int max_digit_w = static_cast<int>(0.24 * static_cast<double>(rw));
        static constexpr std::array<int, 7> kSliceV = {440, 404, 368, 334, 302, 274, 250};

        std::vector<uint8_t> w_cnt(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_white(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_red(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_red_dil(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_blue(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_blue_dil(static_cast<size_t>(rw), 0U);
        std::vector<uint8_t> col_blk(static_cast<size_t>(rw), 0U);
        cv::Mat band_hsv;

        double track_cx = (result_opt && result_opt->line_detected) ?
          static_cast<double>(result_opt->centroid.x) : (0.5 * static_cast<double>(rw));
        bool have_prev = false;
        int prev_l = 0, prev_r = rw - 1, prev_v = fh - 1;

        for (size_t si = 0U; si < kSliceV.size(); ++si) {
          const int v_img = std::clamp(
            static_cast<int>(std::llround(static_cast<double>(kSliceV[si]) * v_scale)),
            2, fh - 3);
          const int y0 = std::max(0, v_img - 2);
          const int y1 = std::min(fh, v_img + 3);
          const int bh = y1 - y0;
          cv::cvtColor(frame_bgr(cv::Rect(0, y0, rw, bh)), band_hsv, cv::COLOR_BGR2HSV);

          std::fill(w_cnt.begin(), w_cnt.end(), 0U);
          std::fill(col_red.begin(), col_red.end(), 0U);
          std::fill(col_red_dil.begin(), col_red_dil.end(), 0U);
          if (enable_blue_digit_bridge_) {
            std::fill(col_blue.begin(), col_blue.end(), 0U);
            std::fill(col_blue_dil.begin(), col_blue_dil.end(), 0U);
            std::fill(col_blk.begin(), col_blk.end(), 0U);
          }

          for (int y = 0; y < bh; ++y) {
            const cv::Vec3b * hsv_ptr = band_hsv.ptr<cv::Vec3b>(y);
            const cv::Vec3b * bgr_ptr = frame_bgr.ptr<cv::Vec3b>(y0 + y);
            for (int x = 0; x < rw; ++x) {
              const int h = static_cast<int>(hsv_ptr[x][0]);
              const int s = static_cast<int>(hsv_ptr[x][1]);
              const int v = static_cast<int>(hsv_ptr[x][2]);

              bool is_w = false;
              if (use_white_filter_) {
                is_w = (h >= white_h_low_ && h <= white_h_high_ &&
                        s <= white_s_max_ && v >= white_v_min_);
              } else {
                const int b = static_cast<int>(bgr_ptr[x][0]);
                const int g = static_cast<int>(bgr_ptr[x][1]);
                const int r = static_cast<int>(bgr_ptr[x][2]);
                const int gray_v = (29 * b + 150 * g + 77 * r) >> 8;
                is_w = invert_binary_ ?
                  (static_cast<double>(gray_v) <= binary_threshold_) :
                  (static_cast<double>(gray_v) >= binary_threshold_);
              }
              if (is_w) {
                w_cnt[static_cast<size_t>(x)]++;
              }

              const bool is_r =
                ((h >= red_h_low_1_ && h <= red_h_high_1_) ||
                 (h >= red_h_low_2_ && h <= red_h_high_2_)) &&
                (s >= red_s_min_) && (v >= red_v_min_);
              if (is_r) {
                col_red[static_cast<size_t>(x)] = 1U;
              }

              if (enable_blue_digit_bridge_) {
                if (h >= 90 && h <= 135 && s >= 65 && v >= 45) {
                  col_blue[static_cast<size_t>(x)] = 1U;
                }
                if (s <= 100 && v <= 105) {
                  col_blk[static_cast<size_t>(x)] = 1U;
                }
              }
            }
          }

          const uint8_t min_w = static_cast<uint8_t>(std::max(1, (bh * 2) / 5));
          for (int x = 0; x < rw; ++x) {
            col_white[static_cast<size_t>(x)] = (w_cnt[static_cast<size_t>(x)] >= min_w) ? 1U : 0U;
            if (col_red[static_cast<size_t>(x)] != 0U) {
              const int x0 = std::max(0, x - 3);
              const int x1 = std::min(rw - 1, x + 3);
              for (int dx = x0; dx <= x1; ++dx) {
                col_red_dil[static_cast<size_t>(dx)] = 1U;
              }
            }
          }

          // 1D interior red bridging
          {
            int x = 0;
            while (x < rw) {
              if (col_red_dil[static_cast<size_t>(x)] == 0U) { ++x; continue; }
              const int rx0 = x;
              while (x < rw && col_red_dil[static_cast<size_t>(x)] != 0U) { ++x; }
              const int rx1 = x - 1;
              bool wl = false, wr = false;
              for (int lx = std::max(0, rx0 - 16); lx < rx0; ++lx) {
                if (col_white[static_cast<size_t>(lx)] != 0U) { wl = true; break; }
              }
              for (int rx = rx1 + 1; rx <= std::min(rw - 1, rx1 + 16); ++rx) {
                if (col_white[static_cast<size_t>(rx)] != 0U) { wr = true; break; }
              }
              if (wl && wr) {
                for (int bx = rx0; bx <= rx1; ++bx) {
                  col_white[static_cast<size_t>(bx)] = 1U;
                }
              }
            }
          }

          // 1D interior blue digit bridging
          if (enable_blue_digit_bridge_) {
            for (int x = 0; x < rw; ++x) {
              if (col_blue[static_cast<size_t>(x)] != 0U) {
                const int x0 = std::max(0, x - 2);
                const int x1 = std::min(rw - 1, x + 2);
                for (int dx = x0; dx <= x1; ++dx) {
                  col_blue_dil[static_cast<size_t>(dx)] = 1U;
                }
              }
            }
            int x = 0;
            while (x < rw) {
              if (col_blue_dil[static_cast<size_t>(x)] == 0U) { ++x; continue; }
              const int bx0 = x;
              while (x < rw && col_blue_dil[static_cast<size_t>(x)] != 0U) { ++x; }
              const int bx1 = x - 1;
              if (bx1 - bx0 + 1 > max_digit_w || bx0 < 6 || bx1 > rw - 7) continue;
              bool wl = false, wr = false;
              int kl = 0, kr = 0;
              for (int lx = bx0 - 6; lx < bx0; ++lx) {
                if (col_white[static_cast<size_t>(lx)] != 0U) wl = true;
                if (col_blk[static_cast<size_t>(lx)] != 0U) kl++;
              }
              for (int rx = bx1 + 1; rx <= bx1 + 6; ++rx) {
                if (col_white[static_cast<size_t>(rx)] != 0U) wr = true;
                if (col_blk[static_cast<size_t>(rx)] != 0U) kr++;
              }
              if (wl && wr && kl <= 2 && kr <= 2) {
                for (int cx = bx0; cx <= bx1; ++cx) {
                  col_white[static_cast<size_t>(cx)] = 1U;
                }
              }
            }
          }

          int best_l = -1, best_r = -1;
          double best_dist = 1e9;
          int run_l = -1;
          for (int x = 0; x <= rw; ++x) {
            const bool ok = (x < rw) && (col_white[static_cast<size_t>(x)] != 0U);
            if (ok && run_l < 0) {
              run_l = x;
            } else if (!ok && run_l >= 0) {
              const int run_r = x - 1;
              if (run_r - run_l >= 18) {
                bool cand_ok = true;
                if (have_prev) {
                  const int ov_l = std::max(run_l, prev_l);
                  const int ov_r = std::min(run_r, prev_r);
                  if (run_r < prev_l - 30 || run_l > prev_r + 30) {
                    cand_ok = false;
                  } else {
                    // Fast 5-point vertical continuity probe directly on frame_bgr
                    const int mid_x = std::clamp(
                      (ov_r >= ov_l) ? ((ov_l + ov_r) / 2) : ((run_l + run_r) / 2),
                      4, rw - 5);
                    int v_pass = 0;
                    for (int k = 1; k <= 5; ++k) {
                      const int py = std::clamp(prev_v + ((v_img - prev_v) * k) / 6, 0, fh - 1);
                      const cv::Vec3b * prow = frame_bgr.ptr<cv::Vec3b>(py);
                      bool row_pass = false;
                      for (int dx = -4; dx <= 4; dx += 4) {
                        const cv::Vec3b & px = prow[mid_x + dx];
                        const int b = static_cast<int>(px[0]);
                        const int g = static_cast<int>(px[1]);
                        const int r = static_cast<int>(px[2]);
                        const int mn = std::min(b, std::min(g, r));
                        const int mx = std::max(b, std::max(g, r));
                        const bool white_ish = use_white_filter_
                          ? (mn >= 90 && (mx - mn) <= 68)
                          : (invert_binary_ ?
                             (((29 * b + 150 * g + 77 * r) >> 8) <= binary_threshold_) :
                             (((29 * b + 150 * g + 77 * r) >> 8) >= binary_threshold_));
                        const bool red_ish = (r >= 90 && r > g + 25 && r > b + 25);
                        if (white_ish || red_ish) {
                          row_pass = true;
                          break;
                        }
                      }
                      if (row_pass) v_pass++;
                    }
                    if (v_pass < 3) {
                      cand_ok = false;
                    }
                  }
                }
                if (cand_ok) {
                  const double rcx = 0.5 * static_cast<double>(run_l + run_r);
                  const double d = std::abs(rcx - track_cx);
                  if (d < best_dist) {
                    best_dist = d;
                    best_l = run_l;
                    best_r = run_r;
                  }
                }
              }
              run_l = -1;
            }
          }

          if (best_l < 0 || (!have_prev && best_dist > 0.35 * static_cast<double>(rw))) {
            if (have_prev) break;
            continue;
          }

          // Reject slice edges occluded by nearby red cones or 3D cone bbox
          bool red_near_l = false, red_near_r = false;
          const int lx_lo = std::max(0, best_l - 14), lx_hi = std::min(rw - 1, best_l + 6);
          const int rx_lo = std::max(0, best_r - 6), rx_hi = std::min(rw - 1, best_r + 14);
          for (int x = lx_lo; x <= lx_hi; ++x) {
            if (col_red_dil[static_cast<size_t>(x)] != 0U) { red_near_l = true; break; }
          }
          for (int x = rx_lo; x <= rx_hi; ++x) {
            if (col_red_dil[static_cast<size_t>(x)] != 0U) { red_near_r = true; break; }
          }
          if (g_red_avoid.valid && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line) {
            const cv::Rect & bb = g_red_avoid.bbox_img;
            if (v_img >= bb.y - 8 && v_img <= bb.y + bb.height + 8) {
              if (best_l >= bb.x - 10 && best_l <= bb.x + bb.width + 10) red_near_l = true;
              if (best_r >= bb.x - 10 && best_r <= bb.x + bb.width + 10) red_near_r = true;
            }
            for (size_t mc = 0U; mc < g_red_avoid.num_multi_cones; ++mc) {
              const auto & co = g_red_avoid.multi_cones[mc];
              if (co.seen && std::abs(static_cast<double>(v_img) - co.cone_v) <= 45.0) {
                if (best_l >= co.cone_left_u - 10.0 && best_l <= co.cone_right_u + 10.0) {
                  red_near_l = true;
                }
                if (best_r >= co.cone_left_u - 10.0 && best_r <= co.cone_right_u + 10.0) {
                  red_near_r = true;
                }
              }
            }
          }

          RawRoadSlice sl;
          sl.valid = true;
          sl.v_img = static_cast<double>(v_img);
          sl.left_u = static_cast<double>(best_l);
          sl.right_u = static_cast<double>(best_r);
          sl.left_bounded = (best_l > 12) && !red_near_l;
          sl.right_bounded = (best_r < rw - 13) && !red_near_r;
          if (sl.left_bounded || sl.right_bounded) {
            raw_slices[n_raw_slices++] = sl;
          }
          track_cx = 0.5 * static_cast<double>(best_l + best_r);
          prev_l = best_l;
          prev_r = best_r;
          prev_v = v_img;
          have_prev = true;
        }
      }

      const GroundCorridor corridor = ground_corridor_tracker_.update(
        now.seconds(), red_odom_fresh, odom_x_m_, odom_y_m_, odom_unwrapped_yaw_rad_,
        ground_cone_traj_planner_.config().front_overhang_m,
        raw_slices.data(), n_raw_slices,
        pre_avoid_nominal_yaw, pre_avoid_nominal_speed);

      ConeTrajInput cti;
      cti.now_sec = now.seconds();
      if (g_red_avoid.valid && !g_red_avoid.is_red_zone && !g_red_avoid.is_red_line) {
        if (g_red_avoid.num_multi_cones > 0U) {
          cti.cones = g_red_avoid.multi_cones;
          cti.num_cones = g_red_avoid.num_multi_cones;
        } else {
          cti.cones[0].seen = true;
          cti.cones[0].cone_u = g_red_avoid.bottom_img.x;
          cti.cones[0].cone_v = g_red_avoid.bottom_img.y;
          cti.cones[0].cone_left_u = g_red_avoid.cone_base_left_u;
          cti.cones[0].cone_right_u = g_red_avoid.cone_base_right_u;
          cti.num_cones = 1U;
        }
      }
      cti.corridor = corridor;
      cti.odom_valid = red_odom_fresh;
      cti.odom_x_m = odom_x_m_;
      cti.odom_y_m = odom_y_m_;
      cti.odom_yaw_rad = odom_unwrapped_yaw_rad_;
      cti.odom_speed_mps = odom_linear_speed_;
      cti.nominal_speed_mps = pre_avoid_nominal_speed;
      cti.nominal_yaw_rps = pre_avoid_nominal_yaw;
      cti.map_bias_dir = active_track_map_snapshot_.red_avoid_curve_bias_dir;

      const ConeTrajDecision ct_dec = ground_cone_traj_planner_.step(cti);
      if (ground_traj_active_override) {
        if (ct_dec.override_control) {
          linear_speed = ct_dec.speed;
          yaw_rate = ct_dec.yaw;
          current_state = TrackState::TRACKING;
          publish_avoid_cmd = true;
          if (ct_dec.infeasible_blocked) {
            publish_stop_cmd = true;
            publish_avoid_cmd = false;
          }
        } else if (soft_red_active || cone_entry_preview || publish_avoid_cmd) {
          linear_speed = pre_avoid_nominal_speed;
          yaw_rate = pre_avoid_nominal_yaw;
          publish_avoid_cmd = false;
        }
      }

      if (ground_cone_traj_state_pub_ &&
          (ct_dec.phase != ConeTrajPhase::IDLE ||
           ground_cone_traj_last_phase_ != ConeTrajPhase::IDLE))
      {
        char tbuf[320];
        std::snprintf(
          tbuf, sizeof(tbuf),
          "mode=%s phase=%s side=%d ovr=%d blk=%d x=%.2f y=%.2f cc=%.3f bc=%.3f lg=%.2f rg=%.2f v=%.2f w=%.2f cap=%.2f conf=%.2f %s",
          ground_cone_traj_shadow_only_ ? "SHADOW" : "ACTIVE",
          cone_traj_phase_name(ct_dec.phase),
          ct_dec.side, ct_dec.override_control ? 1 : 0, ct_dec.infeasible_blocked ? 1 : 0,
          ct_dec.cone_x_m, ct_dec.cone_y_m, ct_dec.min_cone_clear_m, ct_dec.min_border_clear_m,
          ct_dec.left_gap_m, ct_dec.right_gap_m, ct_dec.speed, ct_dec.yaw,
          ct_dec.recommended_speed_cap_mps, ct_dec.corridor_conf, ct_dec.reason);
        std_msgs::msg::String tmsg;
        tmsg.data = tbuf;
        ground_cone_traj_state_pub_->publish(tmsg);
      }

      const bool t_phase_chg = (ct_dec.phase != ground_cone_traj_last_phase_);
      const bool t_hb = (ct_dec.phase != ConeTrajPhase::IDLE) &&
                        ((now - ground_cone_traj_last_log_time_).seconds() >= 0.40);
      if (t_phase_chg || t_hb) {
        RCLCPP_INFO(
          this->get_logger(),
          "[GroundConeTraj %s] phase=%s side=%d ovr=%d x=%.2fm y=%.2fm cc=%.3fm bc=%.3fm v=%.2f w=%.2f (%s)",
          ground_cone_traj_shadow_only_ ? "SHADOW" : "ACTIVE",
          cone_traj_phase_name(ct_dec.phase), ct_dec.side, ct_dec.override_control ? 1 : 0,
          ct_dec.cone_x_m, ct_dec.cone_y_m, ct_dec.min_cone_clear_m, ct_dec.min_border_clear_m,
          ct_dec.speed, ct_dec.yaw, ct_dec.reason);
        ground_cone_traj_last_phase_ = ct_dec.phase;
        ground_cone_traj_last_log_time_ = now;
      }
    }
  }

  // ============================================================
  // 完整多角度终点停车状态机（模块1：ARMED -> END_LOCKED -> BRAKING -> SETTLED）
  // ============================================================
  if (enable_finish_stop_controller_) {
    FinishStopInput fs_in;
    fs_in.now_sec = now.seconds();
    fs_in.yellow_line_detected = (result_opt && result_opt->yellow_line_detected);
    fs_in.yellow_count = yellow_line_detection_count_;
    fs_in.finish_zone_likelihood = active_track_map_snapshot_.finish_zone_likelihood;
    fs_in.dist_to_finish_hint_m = active_track_map_snapshot_.dist_to_finish_m;
    if (result_opt) {
      fs_in.obs = result_opt->finish_obs;
    }
    fs_in.odom_valid = odom_received_ && ((now - odom_receive_time_).seconds() <= 0.30);
    fs_in.odom_x_m = odom_x_m_;
    fs_in.odom_y_m = odom_y_m_;
    fs_in.odom_yaw_rad = odom_unwrapped_yaw_rad_;
    fs_in.odom_speed_mps = odom_linear_speed_;
    fs_in.odom_yaw_rate_rps = odom_angular_z_;
    fs_in.nominal_speed_mps = linear_speed;
    fs_in.nominal_yaw_rps = yaw_rate;

    const FinishStopDecision fs_dec = finish_stop_controller_.step(fs_in);

    if (finish_stop_state_pub_) {
      char fbuf[256];
      std::snprintf(
        fbuf, sizeof(fbuf),
        "mode=%s state=%s ovr=%d stop=%d perm=%d drem=%.2f dbrk=%.2f ang=%.1f v=%.2f w=%.2f reason=%s",
        finish_stop_shadow_only_ ? "SHADOW" : "ACTIVE",
        finish_stop_state_name(fs_dec.state),
        fs_dec.override_control ? 1 : 0,
        fs_dec.publish_stop ? 1 : 0,
        fs_dec.permanent_stopped ? 1 : 0,
        fs_dec.predicted_dist_to_end_m,
        fs_dec.brake_trigger_dist_m,
        fs_dec.bar_angle_deg,
        fs_dec.speed, fs_dec.yaw, fs_dec.reason);
      std_msgs::msg::String fs_msg;
      fs_msg.data = fbuf;
      finish_stop_state_pub_->publish(fs_msg);
    }

    if (fs_dec.state != finish_stop_last_logged_state_) {
      RCLCPP_INFO(
        this->get_logger(),
        "[FinishStop %s] %s -> %s (drem=%.2fm, dbrk=%.2fm, ang=%.1fdeg, reason=%s)",
        finish_stop_shadow_only_ ? "SHADOW" : "ACTIVE",
        finish_stop_state_name(finish_stop_last_logged_state_),
        finish_stop_state_name(fs_dec.state),
        fs_dec.predicted_dist_to_end_m,
        fs_dec.brake_trigger_dist_m,
        fs_dec.bar_angle_deg,
        fs_dec.reason);
      finish_stop_last_logged_state_ = fs_dec.state;
    }

    if (!finish_stop_shadow_only_ && fs_dec.override_control) {
      if (fs_dec.state == FinishStopState::BRAKING ||
          fs_dec.state == FinishStopState::SETTLED)
      {
        reverse_brake_active_ = false;
        yellow_line_stop_active_ = false;
        if (fs_dec.permanent_stopped) {
          permanent_stop_ = true;
        }
      }
      linear_speed = fs_dec.speed;
      yaw_rate = fs_dec.yaw;
      publish_stop_cmd = fs_dec.publish_stop;
      if (fs_dec.publish_stop || fs_dec.state == FinishStopState::BRAKING) {
        publish_avoid_cmd = false;
      }
    }
  }

  // ============================================================
  // 智能丢线恢复（模块4：历史轨迹 + 航向/里程计 + 双地图提示融合 + 安全退出）
  // ============================================================
  if (enable_smart_line_lost_recovery_) {
    const bool special_maneuver_active =
      yellow_stop_now || tjunction_active_ || intersection_active_ || red_turning_;
    if (special_maneuver_active) {
      line_lost_recovery_.reset();
      line_lost_last_logged_phase_ = LineLostPhase::TRACKING;
    } else {
      LineLostStepInput ll_in;
      ll_in.now_sec = now.seconds();
      ll_in.line_detected = (result_opt && result_opt->line_detected);
      if (result_opt) {
        ll_in.near_error = result_opt->near_error;
        ll_in.far_error = result_opt->far_error;
      }
      ll_in.nominal_speed_mps = linear_speed;
      ll_in.nominal_yaw_rps = yaw_rate;
      ll_in.odom_valid = odom_received_ && ((now - odom_receive_time_).seconds() <= 0.30);
      ll_in.odom_total_dist_m = odom_total_dist_m_;
      ll_in.odom_yaw_rad = odom_unwrapped_yaw_rad_;
      ll_in.map_hint_dir = active_track_map_snapshot_.lost_line_recovery_hint_dir;
      ll_in.map_hint_valid = (active_track_map_snapshot_.map_type != TrackMapType::NONE);
      ll_in.yield_to_finish_stop =
        enable_finish_stop_controller_ && !finish_stop_shadow_only_ &&
        (finish_stop_controller_.state() == FinishStopState::END_LOCKED ||
         finish_stop_controller_.state() == FinishStopState::BRAKING ||
         finish_stop_controller_.state() == FinishStopState::SETTLED);

      const LineLostDecision ll_dec = line_lost_recovery_.step(ll_in);

      if (line_lost_state_pub_) {
        char lbuf[224];
        std::snprintf(
          lbuf, sizeof(lbuf),
          "phase=%s ovr=%d stop=%d dir=%d ds=%.2f dyaw=%.1f dt=%.2f v=%.2f w=%.2f reason=%s",
          line_lost_phase_name(ll_dec.phase),
          ll_dec.override_control ? 1 : 0,
          ll_dec.publish_stop ? 1 : 0,
          ll_dec.chosen_dir,
          ll_dec.lost_dist_m,
          ll_dec.lost_yaw_deg,
          ll_dec.lost_time_sec,
          ll_dec.speed,
          ll_dec.yaw,
          ll_dec.reason);
        std_msgs::msg::String ll_msg;
        ll_msg.data = lbuf;
        line_lost_state_pub_->publish(ll_msg);
      }

      if (ll_dec.phase != line_lost_last_logged_phase_) {
        RCLCPP_INFO(
          this->get_logger(),
          "[LineLostRecovery] %s -> %s (dir=%d, ds=%.2fm, dyaw=%.1fdeg, dt=%.2fs, reason=%s)",
          line_lost_phase_name(line_lost_last_logged_phase_),
          line_lost_phase_name(ll_dec.phase),
          ll_dec.chosen_dir, ll_dec.lost_dist_m, ll_dec.lost_yaw_deg,
          ll_dec.lost_time_sec, ll_dec.reason);
        line_lost_last_logged_phase_ = ll_dec.phase;
      }

      if (ll_dec.override_control && !ll_in.yield_to_finish_stop) {
        linear_speed = ll_dec.speed;
        yaw_rate = ll_dec.yaw;
        publish_stop_cmd = ll_dec.publish_stop;
        if (ll_dec.phase == LineLostPhase::SAFETY_ABORT) {
          current_state = TrackState::LOST;
          publish_avoid_cmd = false;
        }
      }
    }
  }

  // ============================================================
  // 最终安全锁：黄色停车拥有最高优先级，任何后续控制都不能覆盖
  // ============================================================
  if (permanent_stop_ ||
      (yellow_line_stop_active_ && since_yellow_detection < yellow_stop_duration_))
  {
    current_state = TrackState::YELLOW_LINE_DETECTED;
    linear_speed = 0.0;
    yaw_rate = 0.0;
    publish_stop_cmd = true;
    publish_avoid_cmd = false;
    red_committed_dir_ = 0;
    red_slew_initialized_ = false;
    red_last_active_valid_ = false;
    red_last_was_zone_or_line_ = false;
  }

  if (!yellow_stop_now &&
      !(enable_finish_stop_controller_ && !finish_stop_shadow_only_ &&
        (finish_stop_controller_.state() == FinishStopState::BRAKING ||
         finish_stop_controller_.state() == FinishStopState::SETTLED)) &&
      linear_speed > 0.0)
  {
    g_motion.valid = true;
    g_motion.last_linear = linear_speed;
    g_motion.last_yaw = yaw_rate;
  }

  if (result_opt && debug_enabled_ && debug_pub_.getNumSubscribers() > 0) {
    publish_debug_image(msg, frame_bgr, *result_opt);
  }

  // 岔路实验模式限制正常巡线转向指令的变化率；停车、丢线、避障、T-merge 均绕过。
  const bool curve_preview_enabled =
    this->get_parameter("enable_curve_preview_steering").as_bool();
  if (curve_preview_enabled && current_state == TrackState::TRACKING &&
      result_opt && result_opt->line_detected && !publish_stop_cmd &&
      !publish_avoid_cmd && !reverse_brake_active_ && !red_turning_)
  {
    const double slew_rate = std::max(
      0.1, this->get_parameter("curve_preview_yaw_slew_rate").as_double());
    if (!curve_preview_yaw_initialized_) {
      curve_preview_last_yaw_rate_ = yaw_rate;
      curve_preview_yaw_initialized_ = true;
    } else {
      const double dt = clamp((now - curve_preview_last_time_).seconds(), 0.0, 0.10);
      const double max_delta = slew_rate * dt;
      yaw_rate = clamp(
        yaw_rate,
        curve_preview_last_yaw_rate_ - max_delta,
        curve_preview_last_yaw_rate_ + max_delta);
      curve_preview_last_yaw_rate_ = yaw_rate;
    }
    curve_preview_last_time_ = now;
  } else {
    curve_preview_yaw_initialized_ = false;
  }

  if (cone_entry_preview && !soft_red_active && !tjunction_active_ &&
      current_state == TrackState::TRACKING && !publish_stop_cmd && !publish_avoid_cmd &&
      std::abs(yaw_rate) >= 0.35 &&
      line_follower::limit_red_cone_entry_speed(
        linear_speed, yaw_rate, red_cone_entry_speed))
  {
    g_motion.last_linear = linear_speed;
    g_motion.last_yaw = yaw_rate;
    if (curve_preview_yaw_initialized_) {
      curve_preview_last_yaw_rate_ = yaw_rate;
    }
    if (red_slew_initialized_) {
      red_slew_last_yaw_ = yaw_rate;
    }
  }

  // 反向脉冲期间由 20 ms 定时器独占输出；图像回调不得用普通停车零速覆盖它。
  if (!reverse_brake_active_) {
    publish_cmd_vel(linear_speed, yaw_rate, publish_stop_cmd, publish_avoid_cmd);
  }

  if (odom_received_ &&
      (enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_))
  {
    const bool det_right_now = det_right_pulse_active_ && (now <= det_right_pulse_until_);
    if (!det_right_now) {
      det_right_pulse_active_ = false;
    }

    ForkMapInput mm_in;
    mm_in.total_dist_m = odom_total_dist_m_;
    mm_in.unwrapped_yaw_rad = odom_unwrapped_yaw_rad_;
    mm_in.linear_speed_mps = odom_linear_speed_;
    mm_in.angular_z_rps = odom_angular_z_;
    mm_in.det_right_active = det_right_now;
    mm_in.red_avoid_active = publish_avoid_cmd && !tjunction_active_;
    mm_in.line_lost = (current_state == TrackState::LOST);
    mm_in.t_merge_triggered = tjunction_triggered_this_tick || tjunction_active_;
    mm_in.t_merge_completed = tjunction_completed_this_tick;

    const auto & snap = fork_map_memory_.update(mm_in);

    if (enable_fork_map_memory_tmerge_arm_ && enable_tjunction_merge_ &&
        snap.arm_tmerge && !tjunction_armed_ && !tjunction_active_ && !tjunction_done_)
    {
      tjunction_armed_ = true;
      tjunction_armed_yellow_count_ = yellow_line_detection_count_;
      tjunction_last_det_time_ = now;
      // Anchor at Branch-2 classification start minus observed decision span so post_dist gate tracks smoothly.
      tjunction_arm_dist_m_ = std::max(0.0, odom_total_dist_m_ - std::max(0.45, snap.window_dist_m));
      tjunction_narrow_frames_ = 0;
      tjunction_wall_confirm_ = 0;
      RCLCPP_INFO(
        this->get_logger(),
        "[MapMem Arm] Opt-in T-merge armed from ForkMapMemory: seg=%s branch=%s s=%.2fm dyaw=%.1f mono=%.2f (yellow=%d).",
        segment_name(snap.segment), branch_name(snap.branch),
        snap.calibrated_lap_dist_m, snap.window_net_dyaw_deg, snap.window_monotonicity,
        yellow_line_detection_count_);
    }

    if (enable_fork_map_memory_shadow_) {
      if (fork_map_state_pub_) {
        char buf[384];
        std::snprintf(
          buf, sizeof(buf),
          "lap=%d seg=%s branch=%s s=%.2f dyaw=%.1f mono=%.2f curv=%.2f avoid=%.2f "
          "arm=%d next=%s(%.2f) slow=%.2f fin=%.2f hint=%d bias=%d y=%d",
          snap.lap_index, segment_name(snap.segment), branch_name(snap.branch),
          snap.calibrated_lap_dist_m, snap.window_net_dyaw_deg, snap.window_monotonicity,
          snap.window_curvature_inv_m, snap.window_avoid_ratio,
          snap.arm_tmerge ? 1 : 0, snap.next_landmark_name, snap.dist_to_next_landmark_m,
          snap.pre_slowdown_target_speed_ratio, snap.finish_zone_likelihood,
          snap.lost_line_recovery_hint_dir, snap.red_avoid_curve_bias_dir,
          yellow_line_detection_count_);
        std_msgs::msg::String state_msg;
        state_msg.data = buf;
        fork_map_state_pub_->publish(state_msg);
      }

      const bool state_changed =
        (snap.segment != fork_map_last_logged_segment_) ||
        (snap.branch != fork_map_last_logged_branch_) ||
        (snap.arm_tmerge != fork_map_last_arm_);
      const bool dist_heartbeat =
        (fork_map_last_log_dist_m_ < 0.0) ||
        ((snap.calibrated_lap_dist_m - fork_map_last_log_dist_m_) >= 1.0);
      if (state_changed || dist_heartbeat) {
        RCLCPP_INFO(
          this->get_logger(),
          "[MapMem Shadow] lap=%d seg=%s branch=%s s=%.2fm dyaw=%.1f mono=%.2f arm=%d "
          "next=%s(%.2fm) slow=%.2f fin=%.2f hint=%d bias=%d (real_arm=%d y=%d)",
          snap.lap_index, segment_name(snap.segment), branch_name(snap.branch),
          snap.calibrated_lap_dist_m, snap.window_net_dyaw_deg, snap.window_monotonicity,
          snap.arm_tmerge ? 1 : 0, snap.next_landmark_name, snap.dist_to_next_landmark_m,
          snap.pre_slowdown_target_speed_ratio, snap.finish_zone_likelihood,
          snap.lost_line_recovery_hint_dir, snap.red_avoid_curve_bias_dir,
          tjunction_armed_ ? 1 : 0, yellow_line_detection_count_);
        fork_map_last_logged_segment_ = snap.segment;
        fork_map_last_logged_branch_ = snap.branch;
        fork_map_last_arm_ = snap.arm_tmerge;
        fork_map_last_log_dist_m_ = snap.calibrated_lap_dist_m;
      }
    }
  }

  if (odom_received_ && enable_dual_map_memory_ && map_memory_type_ != "none") {
    const bool det_dir_now = (det_turn_pulse_dir_ != 0) && (now <= det_turn_pulse_until_);
    if (!det_dir_now) {
      det_turn_pulse_dir_ = 0;
    }
    const bool is_fork_map =
      (map_memory_type_ == "fork") ||
      (map_memory_type_ == "auto" && enable_tjunction_merge_);
    if (is_fork_map) {
      if (!(enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_)) {
        const bool det_right_now = det_right_pulse_active_ && (now <= det_right_pulse_until_);
        if (!det_right_now) {
          det_right_pulse_active_ = false;
        }
        ForkMapInput mm_in;
        mm_in.total_dist_m = odom_total_dist_m_;
        mm_in.unwrapped_yaw_rad = odom_unwrapped_yaw_rad_;
        mm_in.linear_speed_mps = odom_linear_speed_;
        mm_in.angular_z_rps = odom_angular_z_;
        mm_in.det_right_active = det_right_now;
        mm_in.red_avoid_active = publish_avoid_cmd && !tjunction_active_;
        mm_in.line_lost = (current_state == TrackState::LOST);
        mm_in.t_merge_triggered = tjunction_triggered_this_tick || tjunction_active_;
        mm_in.t_merge_completed = tjunction_completed_this_tick;
        fork_map_memory_.update(mm_in);
      }
      active_track_map_snapshot_ = to_track_snapshot(
        fork_map_memory_.snapshot(), fork_map_memory_.config());
    } else {
      TrackMapInput tm_in;
      tm_in.total_dist_m = odom_total_dist_m_;
      tm_in.unwrapped_yaw_rad = odom_unwrapped_yaw_rad_;
      tm_in.linear_speed_mps = odom_linear_speed_;
      tm_in.angular_z_rps = odom_angular_z_;
      tm_in.det_right_active = (det_turn_pulse_dir_ < 0);
      tm_in.det_turn_dir = det_turn_pulse_dir_;
      tm_in.red_avoid_active = publish_avoid_cmd;
      tm_in.line_lost = (current_state == TrackState::LOST);
      active_track_map_snapshot_ = ring_map_memory_.update(tm_in);
    }

    if (dual_map_state_pub_) {
      char buf[384];
      std::snprintf(
        buf, sizeof(buf),
        "map=%s lap=%d seg=%s branch=%s s=%.2f dyaw=%.1f kexp=%.2f next=%s(%.2f) "
        "dfin=%.2f fin=%.2f dig=%d vrec=%.2f hint=%d bias=%d y=%d",
        map_type_name(active_track_map_snapshot_.map_type),
        active_track_map_snapshot_.lap_index,
        active_track_map_snapshot_.segment_name,
        active_track_map_snapshot_.branch_name,
        active_track_map_snapshot_.calibrated_lap_dist_m,
        active_track_map_snapshot_.window_net_dyaw_deg,
        active_track_map_snapshot_.expected_curvature_inv_m,
        active_track_map_snapshot_.next_landmark_name,
        active_track_map_snapshot_.dist_to_next_landmark_m,
        active_track_map_snapshot_.dist_to_finish_m,
        active_track_map_snapshot_.finish_zone_likelihood,
        active_track_map_snapshot_.in_digit_zone ? 1 : 0,
        active_track_map_snapshot_.recommended_speed_mps,
        active_track_map_snapshot_.lost_line_recovery_hint_dir,
        active_track_map_snapshot_.red_avoid_curve_bias_dir,
        yellow_line_detection_count_);
      std_msgs::msg::String state_msg;
      state_msg.data = buf;
      dual_map_state_pub_->publish(state_msg);
    }

    const bool changed =
      (dual_map_last_logged_seg_ != active_track_map_snapshot_.segment_name) ||
      (dual_map_last_logged_branch_ != active_track_map_snapshot_.branch_name);
    const bool heartbeat =
      (dual_map_last_log_dist_m_ < 0.0) ||
      ((active_track_map_snapshot_.calibrated_lap_dist_m - dual_map_last_log_dist_m_) >= 1.2);
    if (changed || heartbeat) {
      RCLCPP_INFO(
        this->get_logger(),
        "[DualMapMem %s] mode=%s lap=%d seg=%s branch=%s s=%.2fm next=%s(%.2fm) dfin=%.2fm fin=%.2f kexp=%.2f hint=%d",
        map_type_name(active_track_map_snapshot_.map_type),
        dual_map_memory_shadow_only_ ? "SHADOW" : "ACTIVE",
        active_track_map_snapshot_.lap_index,
        active_track_map_snapshot_.segment_name,
        active_track_map_snapshot_.branch_name,
        active_track_map_snapshot_.calibrated_lap_dist_m,
        active_track_map_snapshot_.next_landmark_name,
        active_track_map_snapshot_.dist_to_next_landmark_m,
        active_track_map_snapshot_.dist_to_finish_m,
        active_track_map_snapshot_.finish_zone_likelihood,
        active_track_map_snapshot_.expected_curvature_inv_m,
        active_track_map_snapshot_.lost_line_recovery_hint_dir);
      dual_map_last_logged_seg_ = active_track_map_snapshot_.segment_name;
      dual_map_last_logged_branch_ = active_track_map_snapshot_.branch_name;
      dual_map_last_log_dist_m_ = active_track_map_snapshot_.calibrated_lap_dist_m;
    }
  } else if (odom_received_ &&
             (enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_))
  {
    active_track_map_snapshot_ = to_track_snapshot(
      fork_map_memory_.snapshot(), fork_map_memory_.config());
  } else {
    active_track_map_snapshot_ = TrackMapSnapshot{};
  }

  if (current_state != last_state_ ||
      current_state == TrackState::LOST ||
      current_state == TrackState::YELLOW_LINE_DETECTED)
  {
    publish_state(current_state);
  }

  last_state_ = current_state;
}

std::optional<ProcessingResult> LineFollowerNode::process_image(
  const cv::Mat & frame_bgr) const
{
  if (frame_bgr.empty()) {
    return std::nullopt;
  }

  const int height = frame_bgr.rows;
  const int width = frame_bgr.cols;

  // ============================================================
  // 1. ROI
  // ============================================================
  const int roi_top = std::clamp(
    static_cast<int>(height * (1.0 - roi_top_ratio_)),
    0,
    height - 1);

  const int roi_bottom = std::clamp(
    height - static_cast<int>(height * roi_bottom_ratio_),
    roi_top + 1,
    height);

  const int roi_height = roi_bottom - roi_top;

  const cv::Rect roi_rect(0, roi_top, width, roi_height);
  const cv::Mat roi = frame_bgr(roi_rect);

  // ============================================================
  // 2. 高斯滤波 + HSV
  // ============================================================
  cv::Mat blurred;
  cv::GaussianBlur(
    roi,
    blurred,
    cv::Size(gaussian_kernel_, gaussian_kernel_),
    0);

  cv::Mat hsv;
  cv::cvtColor(blurred, hsv, cv::COLOR_BGR2HSV);

  // ============================================================
  // 3. 黄色线独立检测
  // ============================================================
  bool yellow_line_detected = false;

  if (use_yellow_filter_) {
    cv::Mat yellow_mask;

    const cv::Scalar lower_yellow(
      static_cast<double>(yellow_h_low_),
      static_cast<double>(yellow_s_min_),
      static_cast<double>(yellow_v_min_));

    const cv::Scalar upper_yellow(
      static_cast<double>(yellow_h_high_),
      255.0,
      255.0);

    cv::inRange(hsv, lower_yellow, upper_yellow, yellow_mask);

    const int yellow_pixels = cv::countNonZero(yellow_mask);
    const double yellow_area_ratio =
      yellow_mask.total() > 0 ?
      static_cast<double>(yellow_pixels) /
        static_cast<double>(yellow_mask.total()) :
      0.0;

    yellow_line_detected =
      yellow_area_ratio >= yellow_area_ratio_threshold_;
  }

  // ============================================================
  // 4. 白色道路 mask
  //
  // use_white_filter=true 时只使用 HSV 白色 mask，
  // 不再和灰度 threshold 做 OR，减少环境高亮/反光污染。
  // ============================================================
  cv::Mat binary;

  if (use_white_filter_) {
    const cv::Scalar lower_white(
      static_cast<double>(white_h_low_),
      0.0,
      static_cast<double>(white_v_min_));

    const cv::Scalar upper_white(
      static_cast<double>(white_h_high_),
      static_cast<double>(white_s_max_),
      255.0);

    cv::inRange(hsv, lower_white, upper_white, binary);
  } else {
    cv::Mat gray;
    cv::cvtColor(blurred, gray, cv::COLOR_BGR2GRAY);

    const int threshold_type =
      invert_binary_ ? cv::THRESH_BINARY_INV : cv::THRESH_BINARY;

    cv::threshold(
      gray,
      binary,
      binary_threshold_,
      255,
      threshold_type);
  }

  // ============================================================
  // 5. 形态学：先去小噪声，再补小断裂 + 内部红障水平桥接（防红锥劈路导致质心瞬移）
  // ============================================================
  cv::morphologyEx(
    binary,
    binary,
    cv::MORPH_OPEN,
    morph_element_,
    cv::Point(-1, -1),
    1);

  cv::morphologyEx(
    binary,
    binary,
    cv::MORPH_CLOSE,
    morph_element_,
    cv::Point(-1, -1),
    morph_iterations_);

  cv::Mat red_mask_raw;
  cv::Mat road_mask = binary.clone();
  cv::Mat hsv_raw;
  if (enable_red_filter_ || enable_blue_digit_bridge_) {
    cv::cvtColor(roi, hsv_raw, cv::COLOR_BGR2HSV);
  }
  if (enable_red_filter_) {
    // 使用未高斯模糊的 ROI 计算原始红色掩码，保留 1cm 细红禁行区条纹
    cv::Mat r1, r2;
    cv::inRange(
      hsv_raw,
      cv::Scalar(static_cast<double>(red_h_low_1_), static_cast<double>(red_s_min_), static_cast<double>(red_v_min_)),
      cv::Scalar(static_cast<double>(red_h_high_1_), 255.0, 255.0),
      r1);
    cv::inRange(
      hsv_raw,
      cv::Scalar(static_cast<double>(red_h_low_2_), static_cast<double>(red_s_min_), static_cast<double>(red_v_min_)),
      cv::Scalar(static_cast<double>(red_h_high_2_), 255.0, 255.0),
      r2);
    cv::bitwise_or(r1, r2, red_mask_raw);

    // 轻微膨胀仅用于弥合锥桶边缘与白路间的抗锯齿缝隙
    cv::Mat red_dil;
    const cv::Mat k5 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
    cv::dilate(red_mask_raw, red_dil, k5);

    // 按行桥接：仅当红色区段左右两侧均紧邻白路（或一侧贴图边且另一侧有大块白路）时
    // 才在 road_mask 中补洞，彻底阻止红锥把单条白路劈成两半，同时绝不把赛道外红锥并入白路。
    const int kSearchMargin = 14;
    const int kBorderWhiteReq = 32;
    for (int y = 0; y < road_mask.rows; ++y) {
      const unsigned char * r_ptr = red_dil.ptr<unsigned char>(y);
      unsigned char * w_ptr = road_mask.ptr<unsigned char>(y);
      int x = 0;
      while (x < road_mask.cols) {
        if (r_ptr[x] == 0) {
          ++x;
          continue;
        }
        const int rx0 = x;
        while (x < road_mask.cols && r_ptr[x] != 0) {
          ++x;
        }
        const int rx1 = x - 1;

        bool white_left = false;
        const int lx0 = std::max(0, rx0 - kSearchMargin);
        for (int lx = lx0; lx < rx0; ++lx) {
          if (w_ptr[lx] != 0) {
            white_left = true;
            break;
          }
        }
        bool white_right = false;
        const int rx_end = std::min(road_mask.cols - 1, rx1 + kSearchMargin);
        for (int rx = rx1 + 1; rx <= rx_end; ++rx) {
          if (w_ptr[rx] != 0) {
            white_right = true;
            break;
          }
        }

        bool should_bridge = (white_left && white_right);
        if (!should_bridge && rx0 <= 2 && white_right) {
          int cnt = 0;
          const int chk_end = std::min(road_mask.cols - 1, rx1 + kBorderWhiteReq + kSearchMargin);
          for (int rx = rx1 + 1; rx <= chk_end; ++rx) {
            if (w_ptr[rx] != 0) {
              cnt++;
            }
          }
          should_bridge = (cnt >= kBorderWhiteReq);
        } else if (!should_bridge && rx1 >= road_mask.cols - 3 && white_left) {
          int cnt = 0;
          const int chk_start = std::max(0, rx0 - kBorderWhiteReq - kSearchMargin);
          for (int lx = chk_start; lx < rx0; ++lx) {
            if (w_ptr[lx] != 0) {
              cnt++;
            }
          }
          should_bridge = (cnt >= kBorderWhiteReq);
        }

        if (should_bridge) {
          for (int bx = rx0; bx <= rx1; ++bx) {
            w_ptr[bx] = 255;
          }
        }
      }
    }
  }

  if (enable_blue_digit_bridge_ && !hsv_raw.empty()) {
    // Bridge interior blue digit disks inside the white track so digit circles (6/8/7/3)
    // do not punch holes in road_mask or kick the line centroid left/right before forks.
    // Strict width (<=24% cols) and zero-black-border guards prevent bridging black-bordered
    // center fork islands or exterior blue floor mats.
    cv::Mat blue_raw, blue_dil, blk_mask;
    cv::inRange(hsv_raw, cv::Scalar(90.0, 65.0, 45.0), cv::Scalar(135.0, 255.0, 255.0), blue_raw);
    const cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::dilate(blue_raw, blue_dil, k3);
    cv::inRange(hsv_raw, cv::Scalar(0.0, 0.0, 0.0), cv::Scalar(180.0, 100.0, 105.0), blk_mask);

    const int max_digit_w = static_cast<int>(0.24 * static_cast<double>(road_mask.cols));
    for (int y = 0; y < road_mask.rows; ++y) {
      const unsigned char * b_ptr = blue_dil.ptr<unsigned char>(y);
      const unsigned char * k_ptr = blk_mask.ptr<unsigned char>(y);
      unsigned char * w_ptr = road_mask.ptr<unsigned char>(y);
      int x = 0;
      while (x < road_mask.cols) {
        if (b_ptr[x] == 0) {
          ++x;
          continue;
        }
        const int bx0 = x;
        while (x < road_mask.cols && b_ptr[x] != 0) {
          ++x;
        }
        const int bx1 = x - 1;
        const int bw = bx1 - bx0 + 1;
        if (bw > max_digit_w || bx0 < 6 || bx1 > road_mask.cols - 7) {
          continue;
        }
        bool white_left = false;
        int black_left = 0;
        for (int lx = bx0 - 6; lx < bx0; ++lx) {
          if (w_ptr[lx] != 0) {
            white_left = true;
          }
          if (k_ptr[lx] != 0) {
            black_left++;
          }
        }
        bool white_right = false;
        int black_right = 0;
        for (int rx = bx1 + 1; rx <= bx1 + 6; ++rx) {
          if (w_ptr[rx] != 0) {
            white_right = true;
          }
          if (k_ptr[rx] != 0) {
            black_right++;
          }
        }
        if (white_left && white_right && black_left <= 2 && black_right <= 2) {
          for (int cx = bx0; cx <= bx1; ++cx) {
            w_ptr[cx] = 255;
          }
        }
      }
    }
  }

  ProcessingResult result{};
  result.line_detected = false;
  result.yellow_line_detected = yellow_line_detected;
  result.roi_bgr = roi.clone();
  result.binary_mask = binary.clone();
  result.road_mask = road_mask;
  result.red_mask_raw = red_mask_raw;
  result.roi_top = roi_rect.y;
  result.roi_bottom = roi_rect.y + roi_rect.height;
  if (enable_visual_finish_stop_ && (yellow_line_detected || yellow_line_stop_active_) &&
      height > 40 && width > 40)
  {
    // Original horizontal 2-layer finish detector on [0.38H .. H] x [0.22W .. 0.78W]:
    // Runs ONLY while yellow line is detected / during yellow stop (0 ms cost during normal driving).
    // Layer 1: horizontal closing black bar directly above yellow line (24px vertical dilate band).
    // Layer 2: original horizontal row-by-row blue END mat directly above black bar
    //          + enclosed white letter blobs + horizontal stroke transitions.
    const int fy0 = std::clamp(static_cast<int>(height * 0.38), 0, height - 2);
    const int fx0 = std::clamp(static_cast<int>(width * 0.18), 0, width - 2);
    const int fx1 = std::clamp(static_cast<int>(width * 0.86), fx0 + 1, width);
    const int cw = fx1 - fx0;
    const int fh = height - fy0;
    const int band_h = std::min(24, std::max(4, fh / 10));

    cv::Mat f_hsv;
    cv::cvtColor(frame_bgr(cv::Rect(fx0, fy0, cw, fh)), f_hsv, cv::COLOR_BGR2HSV);

    cv::Mat f_yel, f_blk, f_blu, f_wht;
    cv::inRange(
      f_hsv,
      cv::Scalar(static_cast<double>(yellow_h_low_), static_cast<double>(yellow_s_min_), static_cast<double>(yellow_v_min_)),
      cv::Scalar(static_cast<double>(yellow_h_high_), 255.0, 255.0),
      f_yel);
    cv::inRange(f_hsv, cv::Scalar(0.0, 0.0, 0.0), cv::Scalar(180.0, 95.0, 110.0), f_blk);
    cv::inRange(f_hsv, cv::Scalar(90.0, 65.0, 45.0), cv::Scalar(135.0, 255.0, 255.0), f_blu);
    cv::inRange(f_hsv, cv::Scalar(0.0, 0.0, 100.0), cv::Scalar(180.0, 65.0, 255.0), f_wht);

    // Fast O(N) vertical 1 x band_h dilation anchored at top (0, 0):
    // row y of dilated mask equals OR of rows [y .. y + band_h - 1] (50x faster than nested loops).
    const cv::Mat v_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(1, band_h));
    cv::Mat f_yel_band, f_blk_band;
    cv::dilate(f_yel, f_yel_band, v_kernel, cv::Point(0, 0), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::dilate(f_blk, f_blk_band, v_kernel, cv::Point(0, 0), 1, cv::BORDER_CONSTANT, cv::Scalar(0));

    // Find top of horizontal yellow line in [0.42H .. 0.98H]
    const int yel_s0 = std::clamp(static_cast<int>(height * 0.42) - fy0, 0, fh - 1);
    const int yel_s1 = std::clamp(static_cast<int>(height * 0.98) - fy0, yel_s0 + 1, fh);
    const int yel_loop_end = std::max(yel_s0 + 1, yel_s1 - band_h);
    const int yel_min_cols = std::max(1, static_cast<int>(cw * 0.25));
    int y_yel_top = -1;
    for (int y = yel_s0; y < yel_loop_end; ++y) {
      if (cv::countNonZero(f_yel_band.row(y)) >= yel_min_cols) {
        y_yel_top = y;
        break;
      }
    }

    // Layer 1: horizontal black bar search window directly above yellow line (or near bottom if yellow passed)
    int b_s0 = 0;
    int b_s1 = fh;
    if (y_yel_top >= 0) {
      const int blk_search_span = 75;
      b_s0 = std::max(static_cast<int>(height * 0.45) - fy0, y_yel_top - blk_search_span);
      b_s1 = std::max(b_s0 + 1, y_yel_top + band_h / 2);
    } else {
      b_s0 = std::clamp(static_cast<int>(height * 0.65) - fy0, 0, fh - 1);
      b_s1 = fh;
    }
    b_s0 = std::clamp(b_s0, 0, fh - 1);
    b_s1 = std::clamp(b_s1, b_s0 + 1, fh);

    int blk_hits = 0;
    int y_blk_best = -1;
    double max_blk_cov = 0.0;
    const int blk_loop_end = std::max(b_s0 + 1, std::min(fh - band_h, b_s1));
    // Scan bottom-up from the yellow line so dark walls/doors above the END banner
    // cannot hijack y_blk_best away from the bottom-most black closing bar.
    for (int y = blk_loop_end - 1; y >= b_s0; --y) {
      const double cov =
        static_cast<double>(cv::countNonZero(f_blk_band.row(y))) / static_cast<double>(cw);
      if (cov >= finish_black_bar_min_cov_) {
        blk_hits++;
        if (cov > max_blk_cov) {
          max_blk_cov = cov;
          y_blk_best = y;
        }
      } else if (blk_hits >= 2 && cov < finish_black_bar_min_cov_ * 0.75) {
        break;
      }
    }
    result.finish_black_cov = max_blk_cov;

    // Layer 2: original horizontal row-by-row blue END mat + enclosed white letter blobs directly above black bar
    const int min_e1 = std::max(4, static_cast<int>(height * 0.42) - fy0);
    if (blk_hits >= 2 && y_blk_best >= 0) {
      int e1 = -1;
      const int e1_start = std::min(fh - 1, y_blk_best + band_h / 2);
      const int e1_stop_span = 28;
      const int e1_stop = std::max(min_e1, y_blk_best - e1_stop_span);
      for (int y = e1_start; y >= e1_stop; --y) {
        const double bcov =
          static_cast<double>(cv::countNonZero(f_blu.row(y))) / static_cast<double>(cw);
        if (bcov >= 0.35) {
          e1 = y + 1;
          break;
        }
      }
      if (e1 > min_e1) {
        const int y_lim = std::max(0, e1 - 140);
        int e0 = e1;
        int miss = 0;
        for (int y = e1 - 1; y >= y_lim; --y) {
          const double bcov =
            static_cast<double>(cv::countNonZero(f_blu.row(y))) / static_cast<double>(cw);
          if (bcov >= 0.35) {
            e0 = y;
            miss = 0;
          } else {
            miss++;
            if (miss >= 3) {
              break;
            }
          }
        }
        const int eh = e1 - e0;
        if (eh >= finish_end_min_height_) {
          const cv::Mat eblu = f_blu(cv::Rect(0, e0, cw, eh));
          const cv::Mat ewht = f_wht(cv::Rect(0, e0, cw, eh));
          const double band_area = std::max(1.0, static_cast<double>(eh * cw));
          const double e_blu = static_cast<double>(cv::countNonZero(eblu)) / band_area;
          const double e_wht = static_cast<double>(cv::countNonZero(ewht)) / band_area;
          result.finish_end_blue_ratio = e_blu;

          if (e_blu >= finish_end_blue_min_ratio_ && e_wht <= 0.45) {
            cv::Mat labels, stats, centroids;
            const int num_lbl = cv::connectedComponentsWithStats(ewht, labels, stats, centroids, 8);
            int blobs = 0;
            const int min_bh = std::max(4, static_cast<int>(eh * 0.14));
            for (int k = 1; k < num_lbl; ++k) {
              const int bx = stats.at<int>(k, cv::CC_STAT_LEFT);
              const int by = stats.at<int>(k, cv::CC_STAT_TOP);
              const int bw = stats.at<int>(k, cv::CC_STAT_WIDTH);
              const int bh = stats.at<int>(k, cv::CC_STAT_HEIGHT);
              const int area = stats.at<int>(k, cv::CC_STAT_AREA);
              if (area < 15 || static_cast<double>(area) > 0.35 * band_area) {
                continue;
              }
              if (static_cast<double>(bw) > 0.45 * static_cast<double>(cw) || bh < min_bh) {
                continue;
              }
              const int px0 = std::max(0, bx - 6);
              const int py0 = std::max(0, by - 4);
              const int px1 = std::min(cw, bx + bw + 6);
              const int py1 = std::min(eh, by + bh + 4);
              const cv::Mat ring = eblu(cv::Rect(px0, py0, px1 - px0, py1 - py0));
              const double ring_denom =
                std::max(1.0, static_cast<double>(ring.total()) - static_cast<double>(area));
              const double ring_blue = static_cast<double>(cv::countNonZero(ring)) / ring_denom;
              if (ring_blue >= 0.35) {
                blobs++;
              }
            }

            int max_trans = 0;
            const int r0 = std::max(0, static_cast<int>(eh * 0.15));
            const int r1 = std::min(eh, std::max(r0 + 1, static_cast<int>(eh * 0.85)));
            for (int r = r0; r < r1; ++r) {
              const unsigned char * ptr = ewht.ptr<unsigned char>(r);
              int tr = 0;
              for (int c = 1; c < cw; ++c) {
                if ((ptr[c] != 0) != (ptr[c - 1] != 0)) {
                  tr++;
                }
              }
              if (tr > max_trans) {
                max_trans = tr;
              }
            }

            result.finish_end_blobs = blobs;
            result.finish_end_transitions = max_trans;
            result.visual_finish_detected =
              (blobs >= finish_end_min_blobs_) && (max_trans >= finish_end_min_transitions_);
          }
        }
      }
    }
  }

  // 多角度黑杠 + END 提前扫描（仅在启用完整终点停车模块且已武装/近终点/见黄线时运行）
  if (enable_finish_stop_controller_ &&
      (finish_stop_controller_.is_armed_or_locked() || yellow_line_detected || yellow_line_stop_active_) &&
      height > 40 && width > 40)
  {
    const int fy0 = std::clamp(static_cast<int>(height * 0.30), 0, height - 2);
    const int fx0 = std::clamp(static_cast<int>(width * 0.12), 0, width - 2);
    const int fx1 = std::clamp(static_cast<int>(width * 0.88), fx0 + 1, width);
    const int cw = fx1 - fx0;
    const int fh = height - fy0;

    cv::Mat f_hsv;
    cv::cvtColor(frame_bgr(cv::Rect(fx0, fy0, cw, fh)), f_hsv, cv::COLOR_BGR2HSV);
    cv::Mat f_blk, f_blu, f_wht;
    cv::inRange(f_hsv, cv::Scalar(0.0, 0.0, 0.0), cv::Scalar(180.0, 95.0, 110.0), f_blk);
    cv::inRange(f_hsv, cv::Scalar(90.0, 65.0, 45.0), cv::Scalar(135.0, 255.0, 255.0), f_blu);
    cv::inRange(f_hsv, cv::Scalar(0.0, 0.0, 100.0), cv::Scalar(180.0, 65.0, 255.0), f_wht);
    const cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(f_blk, f_blk, cv::MORPH_CLOSE, k3);

    std::vector<std::vector<cv::Point>> bar_contours;
    cv::findContours(f_blk, bar_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    double best_v = -1.0;
    for (const auto & bc : bar_contours) {
      if (bc.size() < 4U) {
        continue;
      }
      const cv::RotatedRect rr = cv::minAreaRect(bc);
      double major_len = static_cast<double>(rr.size.width);
      double minor_len = static_cast<double>(rr.size.height);
      double ang_deg = static_cast<double>(rr.angle);
      if (major_len < minor_len) {
        std::swap(major_len, minor_len);
        ang_deg += 90.0;
      }
      while (ang_deg > 90.0) ang_deg -= 180.0;
      while (ang_deg < -90.0) ang_deg += 180.0;
      if (major_len < static_cast<double>(width) * 0.24 ||
          minor_len < 3.0 ||
          (major_len / minor_len) < 3.0 ||
          std::abs(ang_deg) > 35.0)
      {
        continue;
      }
      const double bar_u = static_cast<double>(fx0) + static_cast<double>(rr.center.x);
      const double bar_v = static_cast<double>(fy0) + static_cast<double>(rr.center.y) + 0.5 * minor_len;
      if (bar_v <= best_v) {
        continue;
      }

      // Warp rotated patch right above the bar into axis-aligned upright coordinates.
      const int pw = std::clamp(static_cast<int>(major_len * 0.72), 80, cw);
      const int ph = std::clamp(static_cast<int>(height * 0.22), 64, 120);
      const cv::Point2f pivot(rr.center.x, rr.center.y);
      cv::Mat rot_m = cv::getRotationMatrix2D(pivot, ang_deg, 1.0);
      rot_m.at<double>(0, 2) += 0.5 * static_cast<double>(pw) - rr.center.x;
      rot_m.at<double>(1, 2) += static_cast<double>(ph) - 4.0 - rr.center.y;
      cv::Mat p_blu, p_wht;
      cv::warpAffine(f_blu, p_blu, rot_m, cv::Size(pw, ph), cv::INTER_NEAREST);
      cv::warpAffine(f_wht, p_wht, rot_m, cv::Size(pw, ph), cv::INTER_NEAREST);

      // Verify the strip directly below the bar is track/yellow rather than blue island/background.
      cv::Mat rot_b = cv::getRotationMatrix2D(pivot, ang_deg, 1.0);
      rot_b.at<double>(0, 2) += 0.5 * static_cast<double>(pw) - rr.center.x;
      rot_b.at<double>(1, 2) += 4.0 - rr.center.y;
      cv::Mat b_blu;
      cv::warpAffine(f_blu, b_blu, rot_b, cv::Size(pw, 24), cv::INTER_NEAREST);
      const double below_blue_ratio =
        static_cast<double>(cv::countNonZero(b_blu)) / static_cast<double>(pw * 24);
      if (below_blue_ratio > 0.25) {
        continue;
      }

      int e1 = ph - 2;
      while (e1 > 4 && (static_cast<double>(cv::countNonZero(p_blu.row(e1))) / pw) < 0.30) {
        --e1;
      }
      int e0 = e1;
      int miss = 0;
      for (int r = e1 - 1; r >= 0; --r) {
        if ((static_cast<double>(cv::countNonZero(p_blu.row(r))) / pw) >= 0.30) {
          e0 = r;
          miss = 0;
        } else if (++miss >= 3) {
          break;
        }
      }
      const int eh = e1 - e0;
      if (eh < std::max(16, finish_end_min_height_ - 6)) {
        continue;
      }
      const cv::Mat eblu = p_blu(cv::Rect(0, e0, pw, eh));
      const cv::Mat ewht = p_wht(cv::Rect(0, e0, pw, eh));
      const double b_area = std::max(1.0, static_cast<double>(eh * pw));
      const double e_blu = static_cast<double>(cv::countNonZero(eblu)) / b_area;
      const double e_wht = static_cast<double>(cv::countNonZero(ewht)) / b_area;
      if (e_blu < finish_end_blue_min_ratio_ * 0.80 || e_wht > 0.45) {
        continue;
      }

      cv::Mat labels, stats, centroids;
      const int nlbl = cv::connectedComponentsWithStats(ewht, labels, stats, centroids, 8);
      int blobs = 0;
      const int min_bh = std::max(4, static_cast<int>(eh * 0.14));
      for (int k = 1; k < nlbl; ++k) {
        const int bw = stats.at<int>(k, cv::CC_STAT_WIDTH);
        const int bh = stats.at<int>(k, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(k, cv::CC_STAT_AREA);
        if (area >= 12 && static_cast<double>(area) <= 0.35 * b_area &&
            static_cast<double>(bw) <= 0.45 * pw && bh >= min_bh)
        {
          blobs++;
        }
      }
      int max_tr = 0;
      for (int r = eh / 6; r < (eh * 5) / 6; ++r) {
        const unsigned char * ptr = ewht.ptr<unsigned char>(r);
        int tr = 0;
        for (int c = 1; c < pw; ++c) {
          if ((ptr[c] != 0) != (ptr[c - 1] != 0)) tr++;
        }
        max_tr = std::max(max_tr, tr);
      }
      if (blobs >= finish_end_min_blobs_ && max_tr >= finish_end_min_transitions_) {
        best_v = bar_v;
        result.finish_obs.valid = true;
        result.finish_obs.bar_u = bar_u;
        result.finish_obs.bar_v = bar_v;
        result.finish_obs.bar_angle_rad = ang_deg * 0.017453292519943295;
        result.finish_obs.black_bar_cov = std::min(1.0, major_len / static_cast<double>(cw));
        result.finish_obs.end_blue_ratio = e_blu;
        result.finish_obs.white_blobs = blobs;
        result.finish_obs.transitions = max_tr;
      }
    }
  }

  // ============================================================
  // 6. 最大轮廓只做存在性判断 / fallback / debug
  // ============================================================
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(
    binary,
    contours,
    cv::RETR_EXTERNAL,
    cv::CHAIN_APPROX_SIMPLE);

  bool contour_valid = false;
  cv::Point2f contour_centroid(
    static_cast<float>(width) * 0.5F,
    static_cast<float>(roi_height) * 0.70F);

  const int min_fallback_bottom = static_cast<int>(static_cast<double>(roi_height) * 0.50);
  if (!contours.empty()) {
    double max_area = 0.0;
    size_t best_index = 0;

    for (size_t i = 0; i < contours.size(); ++i) {
      const double area = cv::contourArea(contours[i]);
      if (area <= max_area) {
        continue;
      }
      const cv::Rect bb = cv::boundingRect(contours[i]);
      if (bb.y + bb.height < min_fallback_bottom) {
        continue;
      }
      max_area = area;
      best_index = i;
    }

    if (max_area >= min_contour_area_) {
      contour_valid = true;
      result.bounding_box = cv::boundingRect(contours[best_index]);

      const auto moments = cv::moments(contours[best_index]);
      if (moments.m00 != 0.0) {
        contour_centroid.x =
          static_cast<float>(moments.m10 / moments.m00);
        contour_centroid.y =
          static_cast<float>(moments.m01 / moments.m00);
      } else {
        contour_centroid.x =
          static_cast<float>(
            result.bounding_box.x + result.bounding_box.width / 2.0);
        contour_centroid.y =
          static_cast<float>(
            result.bounding_box.y + result.bounding_box.height / 2.0);
      }
    }
  }

  // ============================================================
  // 7. 局部前视白色通道中心（基于遮挡补洞后的 road_mask，彻底避免红锥劈路跳变）
  // ============================================================
  struct BandRun
  {
    double center{0.0};
    int left{0};
    int right{0};
    int width{0};
  };

  auto find_band_run =
    [&](int y0, int y1, double reference_x) -> std::optional<BandRun>
    {
      y0 = std::clamp(y0, 0, road_mask.rows - 1);
      y1 = std::clamp(y1, y0 + 1, road_mask.rows);

      const cv::Mat band =
        road_mask(cv::Rect(0, y0, road_mask.cols, y1 - y0));

      const int band_height = band.rows;
      if (band_height <= 0) {
        return std::nullopt;
      }

      // 一列中至少 30% 像素是白色，才认为属于道路。
      constexpr double kColumnWhiteRatio = 0.30;
      const int min_white_pixels = std::max(
        1,
        static_cast<int>(
          static_cast<double>(band_height) * kColumnWhiteRatio));

      std::vector<unsigned char> active(road_mask.cols, 0);

      for (int x = 0; x < road_mask.cols; ++x) {
        if (cv::countNonZero(band.col(x)) >= min_white_pixels) {
          active[x] = 1;
        }
      }

      // 太窄的连续白色区域视为反光/噪声。
      constexpr int kMinRunWidth = 20;

      bool found = false;
      BandRun best{};
      double best_distance = 1e9;
      int run_start = -1;

      for (int x = 0; x <= road_mask.cols; ++x) {
        const bool is_active =
          (x < road_mask.cols) ? (active[x] != 0) : false;

        if (is_active && run_start < 0) {
          run_start = x;
        }

        if ((!is_active || x == road_mask.cols) && run_start >= 0) {
          const int run_end = x - 1;
          const int run_width = run_end - run_start + 1;

          if (run_width >= kMinRunWidth) {
            const double center =
              0.5 * static_cast<double>(run_start + run_end);

            double distance;
            if (reference_x >= static_cast<double>(run_start) &&
                reference_x <= static_cast<double>(run_end))
            {
              distance = 0.0;
            } else {
              distance = std::abs(center - reference_x);
            }

            if (!found ||
                distance < best_distance ||
                (std::abs(distance - best_distance) < 1e-6 &&
                 run_width > best.width))
            {
              found = true;
              best.center = center;
              best.left = run_start;
              best.right = run_end;
              best.width = run_width;
              best_distance = distance;
            }
          }

          run_start = -1;
        }
      }

      if (!found) {
        return std::nullopt;
      }

      return best;
    };

  // ============================================================
  // 8. 双采样带
  // near：当前车前道路，权重大
  // far ：提前感知弯道方向
  // ============================================================
  const int far_y0 = static_cast<int>(static_cast<double>(roi_height) * 0.34);
  const int far_y1 = static_cast<int>(static_cast<double>(roi_height) * 0.56);
  const int near_y0 = static_cast<int>(static_cast<double>(roi_height) * 0.62);
  const int near_y1 = static_cast<int>(static_cast<double>(roi_height) * 0.88);

  const double image_center_x = static_cast<double>(width) * 0.5;

  const auto near_run = find_band_run(near_y0, near_y1, image_center_x);
  const std::optional<double> near_center =
    near_run.has_value() ? std::optional<double>(near_run->center) : std::nullopt;

  if (near_run.has_value()) {
    result.near_road_valid = true;
    result.near_road_left = near_run->left;
    result.near_road_right = near_run->right;
    result.narrow_lane_visible =
      (near_run->width >= 40) &&
      (static_cast<double>(near_run->width) <= static_cast<double>(width) * 0.78);
  }

  const double far_reference =
    near_center.has_value() ? near_center.value() : image_center_x;

  const auto far_run = find_band_run(far_y0, far_y1, far_reference);
  const std::optional<double> far_center =
    far_run.has_value() ? std::optional<double>(far_run->center) : std::nullopt;
  const bool near_open_apron = near_run.has_value() &&
    (static_cast<double>(near_run->width) >= static_cast<double>(width) * 0.90);
  const bool far_bounded_curve = far_run.has_value() &&
    (static_cast<double>(far_run->width) < static_cast<double>(width) * 0.72);

  // ============================================================
  // 9. 连续反向弯判别
  //
  // 普通左/右弯：near 与 far 同方向，继续原来的 70/30。
  // 连续反向弯：near 与 far 分居中心线两侧，且两者偏差都足够大、
  //             差值也足够大，并连续确认若干帧后才进入。
  // 进入后先跟 near，避免 near/far 相互抵消；far 主要用于提前降速。
  // ============================================================
  const bool curve_assist_enabled =
    this->get_parameter("enable_continuous_curve_assist").as_bool();
  const double reverse_curve_min_error =
    std::max(0.0, this->get_parameter("reverse_curve_min_error").as_double());
  const double reverse_curve_threshold =
    std::max(0.0, this->get_parameter("reverse_curve_threshold").as_double());
  const int reverse_curve_confirm_frames = std::max(
    1, static_cast<int>(
      this->get_parameter("reverse_curve_confirm_frames").as_int()));
  const int reverse_curve_clear_frames = std::max(
    1, static_cast<int>(
      this->get_parameter("reverse_curve_clear_frames").as_int()));

  const bool near_valid = near_center.has_value();
  const bool far_valid = far_center.has_value();

  double near_error = 0.0;
  double far_error = 0.0;

  if (near_valid) {
    near_error =
      (near_center.value() - image_center_x) / image_center_x;
    near_error = clamp(near_error, -1.0, 1.0);
  }
  if (far_valid) {
    far_error =
      (far_center.value() - image_center_x) / image_center_x;
    far_error = clamp(far_error, -1.0, 1.0);
  }

  g_curve_assist.near_valid = near_valid;
  g_curve_assist.far_valid = far_valid;
  g_curve_assist.near_error = near_error;
  g_curve_assist.far_error = far_error;
  result.near_error = near_error;
  result.far_error = far_error;
  g_curve_assist.curve_level = 0.0;

  if (near_valid) {
    g_curve_assist.curve_level =
      std::max(g_curve_assist.curve_level, std::abs(near_error));
  }
  if (far_valid) {
    g_curve_assist.curve_level =
      std::max(g_curve_assist.curve_level, std::abs(far_error));
  }

  bool reverse_curve_candidate = false;
  if (curve_assist_enabled && near_valid && far_valid) {
    const bool opposite_direction = near_error * far_error < 0.0;
    const bool both_significant =
      std::abs(near_error) >= reverse_curve_min_error &&
      std::abs(far_error) >= reverse_curve_min_error;
    const bool large_difference =
      std::abs(far_error - near_error) >= reverse_curve_threshold;

    reverse_curve_candidate =
      opposite_direction && both_significant && large_difference;
  }

  if (!curve_assist_enabled) {
    g_curve_assist.reverse_curve_active = false;
    g_curve_assist.reverse_confirm_count = 0;
    g_curve_assist.reverse_clear_count = 0;
  } else if (reverse_curve_candidate) {
    g_curve_assist.reverse_clear_count = 0;
    g_curve_assist.reverse_confirm_count++;

    if (!g_curve_assist.reverse_curve_active &&
      g_curve_assist.reverse_confirm_count >= reverse_curve_confirm_frames)
    {
      g_curve_assist.reverse_curve_active = true;
      g_curve_assist.reverse_confirm_count = reverse_curve_confirm_frames;
    }
  } else {
    g_curve_assist.reverse_confirm_count = 0;

    if (g_curve_assist.reverse_curve_active) {
      g_curve_assist.reverse_clear_count++;
      if (g_curve_assist.reverse_clear_count >= reverse_curve_clear_frames) {
        g_curve_assist.reverse_curve_active = false;
        g_curve_assist.reverse_clear_count = 0;
      }
    } else {
      g_curve_assist.reverse_clear_count = 0;
    }
  }

  // ============================================================
  // 10. 生成最终目标点
  // ============================================================
  double target_x = static_cast<double>(contour_centroid.x);
  double target_y = static_cast<double>(contour_centroid.y);
  bool local_target_valid = false;

  if (near_valid && far_valid) {
    const bool map_mem_finish_bend =
      (enable_fork_map_memory_shadow_ || enable_fork_map_memory_tmerge_arm_) &&
      odom_received_ &&
      (fork_map_memory_.snapshot().finish_zone_likelihood >= 0.25 ||
       fork_map_memory_.snapshot().segment == ForkSegment::FINISH_APPROACH);
    const bool post_y_curve_active =
      enable_post_yellow_curve_profile_ &&
      (yellow_line_detection_count_ >= post_yellow_curve_start_count_ || map_mem_finish_bend);
    const double base_far_weight = post_y_curve_active ?
      post_yellow_base_far_weight_ :
      clamp(this->get_parameter("base_far_weight").as_double(), 0.0, 0.50);
    const bool curve_preview_enabled =
      this->get_parameter("enable_curve_preview_steering").as_bool();
    if (curve_preview_enabled) {
      // On an S bend, the near and far targets can point in opposite
      // directions. Use the far target to anticipate the next turn while the
      // near target is still close to center, then hand control back to near
      // as the current turn becomes visible. Once the existing S-curve detector
      // confirms the transition, follow near only to avoid cancelling the
      // current turn with the next one.
      const double max_far_weight = post_y_curve_active ?
        post_yellow_max_far_weight_ :
        clamp(
          this->get_parameter("curve_preview_max_far_weight").as_double(), base_far_weight, 0.65);
      double far_weight = base_far_weight;
      if (near_error * far_error < 0.0) {
        if (curve_assist_enabled && g_curve_assist.reverse_curve_active) {
          far_weight = 0.0;
        } else {
          const double near_turn_progress = clamp(
            std::abs(near_error) / 0.25, 0.0, 1.0);
          const double preview_weight =
            max_far_weight * (1.0 - near_turn_progress);
          far_weight = std::max(0.0, preview_weight);

          if (curve_assist_enabled && reverse_curve_candidate) {
            const int confirm_frames = std::max(
              1, reverse_curve_confirm_frames);
            const double confirm_progress = clamp(
              static_cast<double>(g_curve_assist.reverse_confirm_count) /
              static_cast<double>(confirm_frames), 0.0, 1.0);
            far_weight *= (1.0 - confirm_progress);
          }
        }
      } else {
        const double far_lead = std::max(
          0.0, std::abs(far_error) - std::abs(near_error));
        const double anticipation = clamp(far_lead / 0.20, 0.0, 1.0);
        far_weight += (max_far_weight - base_far_weight) * anticipation;
        if (near_open_apron && far_bounded_curve && std::abs(far_error) >= 0.16) {
          const double apron_lead = clamp((std::abs(far_error) - 0.16) / 0.26, 0.0, 1.0);
          far_weight = std::max(
            far_weight,
            max_far_weight + apron_lead * std::max(0.0, 0.62 - max_far_weight));
        }
      }

      const double near_y = 0.5 * static_cast<double>(near_y0 + near_y1);
      const double far_y = 0.5 * static_cast<double>(far_y0 + far_y1);
      target_x = (1.0 - far_weight) * near_center.value() +
        far_weight * far_center.value();
      target_y = (1.0 - far_weight) * near_y + far_weight * far_y;
    } else if (curve_assist_enabled && g_curve_assist.reverse_curve_active) {
      // Default path is unchanged: follow near during a confirmed S transition.
      target_x = near_center.value();
      target_y = 0.5 * static_cast<double>(near_y0 + near_y1);
    } else {
      // Default base_far_weight=0.30 preserves exact original 70% near + 30% far.
      target_x = (1.0 - base_far_weight) * near_center.value() +
        base_far_weight * far_center.value();

      const double near_y =
        0.5 * static_cast<double>(near_y0 + near_y1);
      const double far_y =
        0.5 * static_cast<double>(far_y0 + far_y1);

      target_y = (1.0 - base_far_weight) * near_y + base_far_weight * far_y;
    }
    local_target_valid = true;
  } else if (near_valid) {
    target_x = near_center.value();
    target_y = 0.5 * static_cast<double>(near_y0 + near_y1);
    local_target_valid = true;
  } else if (far_valid) {
    target_x = far_center.value();
    target_y = 0.5 * static_cast<double>(far_y0 + far_y1);
    local_target_valid = true;
  }

  // 优先使用局部前视结果；只有局部完全失败时才退回原最大轮廓质心。
  if (!local_target_valid && !contour_valid) {
    return result;
  }

  result.line_detected = true;
  result.centroid = cv::Point2f(
    static_cast<float>(target_x),
    static_cast<float>(target_y));
  // 固定纵向参考线（70% near + 30% far），彻底与 curve_preview 动态远端权重解耦。
  result.centroid_ref_y =
    0.70 * (0.5 * static_cast<double>(near_y0 + near_y1)) +
    0.30 * (0.5 * static_cast<double>(far_y0 + far_y1));

  result.error =
    (target_x - image_center_x) / image_center_x;
  result.error = clamp(result.error, -1.0, 1.0);
  result.state = TrackState::TRACKING;

  return result;
}

bool LineFollowerNode::detect_red(
  const cv::Mat & frame_bgr, const ProcessingResult & result,
  const cv::Point2d & line_centroid_roi, double & side_sign,
  cv::Point2d & red_centroid_img, cv::Point2d & div_base_img,
  cv::Point2d & div_target_img, double now_sec) const
{
  side_sign = 0.0;

  // 每次检测先清空当前帧结果。
  g_red_avoid = RedAvoidRuntime{};

  if (!enable_red_filter_ || frame_bgr.empty() || result.red_mask_raw.empty()) {
    return false;
  }

  const bool passable_gap_enabled =
    this->get_parameter("enable_passable_gap_red_avoid").as_bool();
  const int road_roi_top = std::clamp(result.roi_top, 0, frame_bgr.rows - 1);
  const int roi_bottom = std::clamp(result.roi_bottom, road_roi_top + 1, frame_bgr.rows);
  const double red_roi_top_param = this->get_parameter("red_roi_top_ratio").as_double();
  int roi_top = road_roi_top;
  int ext_h = 0;
  cv::Mat mask_raw_storage;
  if (red_roi_top_param > 0.0 && red_roi_top_param < 0.95) {
    const int desired_top = std::clamp(
      static_cast<int>(std::round(static_cast<double>(frame_bgr.rows) * red_roi_top_param)),
      0, road_roi_top);
    if (desired_top < road_roi_top) {
      ext_h = road_roi_top - desired_top;
      roi_top = desired_top;
      const cv::Mat upper_bgr =
        frame_bgr(cv::Rect(0, roi_top, result.red_mask_raw.cols, ext_h));
      cv::Mat upper_hsv, ur1, ur2, upper_red;
      cv::cvtColor(upper_bgr, upper_hsv, cv::COLOR_BGR2HSV);
      cv::inRange(
        upper_hsv,
        cv::Scalar(
          static_cast<double>(red_h_low_1_),
          static_cast<double>(red_s_min_),
          static_cast<double>(red_v_min_)),
        cv::Scalar(static_cast<double>(red_h_high_1_), 255.0, 255.0),
        ur1);
      cv::inRange(
        upper_hsv,
        cv::Scalar(
          static_cast<double>(red_h_low_2_),
          static_cast<double>(red_s_min_),
          static_cast<double>(red_v_min_)),
        cv::Scalar(static_cast<double>(red_h_high_2_), 255.0, 255.0),
        ur2);
      cv::bitwise_or(ur1, ur2, upper_red);
      cv::vconcat(upper_red, result.red_mask_raw, mask_raw_storage);
    }
  }
  const cv::Mat & mask_raw_unmasked =
    mask_raw_storage.empty() ? result.red_mask_raw : mask_raw_storage;
  cv::Mat mask_raw_masked;
  if (enable_red_digit_mask_ && !mask_raw_unmasked.empty()) {
    const auto digit_boxes =
      red_digit_mask_filter_.active_boxes(now_sec, frame_bgr.cols, frame_bgr.rows);
    if (!digit_boxes.empty()) {
      mask_raw_masked = mask_raw_unmasked.clone();
      const cv::Rect roi_bounds(0, roi_top, mask_raw_masked.cols, mask_raw_masked.rows);
      for (const auto & db : digit_boxes) {
        const cv::Rect box_img(db.x, db.y, db.width, db.height);
        const cv::Rect inter = box_img & roi_bounds;
        if (inter.width > 0 && inter.height > 0) {
          const cv::Rect local_rect(
            inter.x, inter.y - roi_top, inter.width, inter.height);
          mask_raw_masked(local_rect).setTo(0);
        }
      }
    }
  }
  const cv::Mat & mask_raw =
    mask_raw_masked.empty() ? mask_raw_unmasked : mask_raw_masked;
  const int roi_h = std::max(1, mask_raw.rows);
  const int roi_w = std::max(1, mask_raw.cols);
  // Keep cone area ratio denominator anchored to base road ROI so distant upper cones aren't rejected.
  const double roi_area = std::max(1.0, static_cast<double>(result.red_mask_raw.total()));

  const double line_aspect_min =
    std::max(1.0, this->get_parameter("red_line_aspect_ratio_min").as_double());
  const double line_width_ratio_min =
    clamp(this->get_parameter("red_line_min_width_ratio").as_double(), 0.0, 1.0);
  const double cone_area_ratio_min =
    std::max(0.0, this->get_parameter("red_cone_area_ratio_threshold").as_double());
  const int cone_min_bbox_width =
    std::max(1, static_cast<int>(this->get_parameter("red_cone_min_bbox_width").as_int()));
  const int cone_min_bbox_height =
    std::max(1, static_cast<int>(this->get_parameter("red_cone_min_bbox_height").as_int()));
  const bool enable_zone_cluster =
    this->get_parameter("enable_red_zone_cluster").as_bool();
  const double zone_min_width_ratio =
    clamp(this->get_parameter("red_zone_min_width_ratio").as_double(), 0.04, 0.9);
  const int zone_min_pixels =
    std::max(20, static_cast<int>(this->get_parameter("red_zone_min_pixels").as_int()));
  const double cone_near_ratio =
    clamp(this->get_parameter("red_near_ratio").as_double(), 0.0, 1.0);
  const double zone_near_ratio =
    clamp(this->get_parameter("red_zone_near_ratio").as_double(), 0.0, 1.0);

  struct RedCandidate
  {
    cv::Rect box;
    double area{0.0};
    double bottom_ratio{0.0};
    double eff_near_ratio{0.38};
    bool is_line{false};
    bool is_zone{false};
  };
  std::vector<RedCandidate> candidates;

  // ============================================================
  // 路径 A：实心红锥 / 横向红线（3x3 开闭运算去散点）
  // ============================================================
  const cv::Mat k3 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::Mat mask_cone;
  cv::morphologyEx(mask_raw, mask_cone, cv::MORPH_OPEN, k3, cv::Point(-1, -1), 1);
  cv::morphologyEx(mask_cone, mask_cone, cv::MORPH_CLOSE, k3, cv::Point(-1, -1), 1);

  std::vector<std::vector<cv::Point>> cone_contours;
  cv::findContours(mask_cone, cone_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  double best_line_area = 0.0;
  cv::Rect best_line_box{};
  for (const auto & c : cone_contours) {
    const double area = cv::contourArea(c);
    if (area <= 0.0) {
      continue;
    }
    const cv::Rect box = cv::boundingRect(c);
    if (box.width <= 0 || box.height <= 0) {
      continue;
    }
    const double aspect = static_cast<double>(box.width) / static_cast<double>(box.height);
    const bool looks_like_line =
      aspect >= line_aspect_min &&
      static_cast<double>(box.width) >= static_cast<double>(frame_bgr.cols) * line_width_ratio_min;

    if (looks_like_line) {
      if (area > best_line_area) {
        best_line_area = area;
        best_line_box = box;
      }
      candidates.push_back(RedCandidate{
        box, area,
        clamp(static_cast<double>(box.y + box.height) / static_cast<double>(roi_h), 0.0, 1.0),
        zone_near_ratio, true, false});
      continue;
    }

    if (box.width < cone_min_bbox_width || box.height < cone_min_bbox_height) {
      continue;
    }
    if ((area / roi_area) < cone_area_ratio_min) {
      continue;
    }
    if (passable_gap_enabled) {
      const int raw_px = cv::countNonZero(mask_raw(box));
      const double raw_fill =
        static_cast<double>(raw_px) / std::max(1.0, static_cast<double>(box.area()));
      const bool hollow_zone =
        (raw_fill < 0.28) ||
        (aspect >= 1.90 && raw_fill < 0.45 &&
         static_cast<double>(box.width) >= static_cast<double>(roi_w) * zone_min_width_ratio);
      if (hollow_zone) {
        if (enable_zone_cluster && raw_px >= zone_min_pixels && box.height >= 10 &&
            static_cast<double>(box.width) >= static_cast<double>(roi_w) * zone_min_width_ratio)
        {
          candidates.push_back(RedCandidate{
            box, static_cast<double>(raw_px),
            clamp(static_cast<double>(box.y + box.height) / static_cast<double>(roi_h), 0.0, 1.0),
            zone_near_ratio, false, true});
        }
        continue;
      }
    }
    candidates.push_back(RedCandidate{
      box, area,
      clamp(static_cast<double>(box.y + box.height) / static_cast<double>(roi_h), 0.0, 1.0),
      cone_near_ratio, false, false});
  }

  if (best_line_area > 0.0) {
    g_red_avoid.red_line_detected = true;
    g_red_avoid.red_line_bbox_img = cv::Rect(
      best_line_box.x, best_line_box.y + roi_top, best_line_box.width, best_line_box.height);
  }

  // ============================================================
  // 路径 B：镂空红色禁行区（24x13cm 细红边框+竖条纹，27x11 闭运算聚类，避免被开运算打碎）
  // ============================================================
  if (enable_zone_cluster) {
    const cv::Mat k_zone = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(27, 11));
    cv::Mat mask_zone;
    cv::morphologyEx(mask_raw, mask_zone, cv::MORPH_CLOSE, k_zone, cv::Point(-1, -1), 1);

    std::vector<std::vector<cv::Point>> zone_contours;
    cv::findContours(mask_zone, zone_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto & c : zone_contours) {
      const cv::Rect box = cv::boundingRect(c);
      if (static_cast<double>(box.width) < static_cast<double>(roi_w) * zone_min_width_ratio ||
          box.height < 10)
      {
        continue;
      }
      const int raw_px = cv::countNonZero(mask_raw(box));
      if (raw_px < zone_min_pixels) {
        continue;
      }
      const double fill = static_cast<double>(raw_px) /
        std::max(1.0, static_cast<double>(box.width * box.height));
      // 镂空禁行区呈明显空心条纹填充率（实心锥桶通常 > 0.72 且已由路径 A 检出）
      if (fill < 0.04 || fill > 0.72) {
        continue;
      }
      // 跳过与已有实心锥桶高度重合的框；反之若本禁行区完整包住小条纹碎片，则移除那些碎片。
      bool overlaps_solid_cone = false;
      for (const auto & existing : candidates) {
        const bool check_existing = passable_gap_enabled ?
          (!existing.is_line) : (!existing.is_zone && !existing.is_line);
        if (check_existing) {
          const cv::Rect inter = existing.box & box;
          const double ref_area = existing.is_zone ?
            static_cast<double>(std::min(box.area(), existing.box.area())) :
            static_cast<double>(box.area());
          if (inter.area() > 0 &&
              static_cast<double>(inter.area()) >= 0.55 * ref_area)
          {
            overlaps_solid_cone = true;
            break;
          }
        }
      }
      if (overlaps_solid_cone) {
        continue;
      }
      candidates.erase(
        std::remove_if(
          candidates.begin(), candidates.end(),
          [&](const RedCandidate & existing) {
            if (existing.is_zone || existing.is_line) {
              return false;
            }
            const cv::Rect inter = existing.box & box;
            return inter.area() > 0 &&
                   static_cast<double>(inter.area()) >= 0.65 * static_cast<double>(existing.box.area()) &&
                   static_cast<double>(box.width) >= 1.5 * static_cast<double>(existing.box.width);
          }),
        candidates.end());
      candidates.push_back(RedCandidate{
        box, static_cast<double>(raw_px),
        clamp(static_cast<double>(box.y + box.height) / static_cast<double>(roi_h), 0.0, 1.0),
        zone_near_ratio, false, true});
    }
  }

  if (candidates.empty()) {
    return false;
  }

  // ============================================================
  // 按最近威胁（bottom_ratio 最大）选择主目标：近处禁行区绝不被远处红锥遮蔽
  // ============================================================
  const auto chosen = *std::max_element(
    candidates.begin(), candidates.end(),
    [](const RedCandidate & a, const RedCandidate & b) {
      const bool a_near = a.bottom_ratio >= a.eff_near_ratio;
      const bool b_near = b.bottom_ratio >= b.eff_near_ratio;
      if (a_near != b_near) {
        return !a_near && b_near;
      }
      if (std::abs(a.bottom_ratio - b.bottom_ratio) > 0.03) {
        return a.bottom_ratio < b.bottom_ratio;
      }
      return a.area < b.area;
    });

  const cv::Rect box = chosen.box;
  const bool use_red_line = chosen.is_line;
  const bool use_red_zone = chosen.is_zone;

  const double aspect_ratio =
    static_cast<double>(box.width) / static_cast<double>(std::max(1, box.height));
  const double contour_area_ratio = chosen.area / roi_area;

  const cv::Point2d red_centroid_roi(
    static_cast<double>(box.x) + static_cast<double>(box.width) * 0.5,
    static_cast<double>(box.y) + static_cast<double>(box.height) * 0.5);
  const cv::Point2d red_bottom_roi(
    static_cast<double>(box.x) + static_cast<double>(box.width) * 0.5,
    static_cast<double>(box.y + box.height));

  // 以 ROI 底部中心为根点，连向未分裂道路中心目标，构建行驶参考线。
  cv::Point2d base(
    static_cast<double>(roi_w) * 0.5,
    static_cast<double>(roi_h));
  const cv::Point2d line_centroid_ext(
    line_centroid_roi.x, line_centroid_roi.y + static_cast<double>(ext_h));
  cv::Point2d v_line = line_centroid_ext - base;

  if (red_divider_angle_rad_ != 0.0) {
    const double angle =
      v_line.x >= 0.0 ? red_divider_angle_rad_ : -red_divider_angle_rad_;
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    v_line = cv::Point2d(
      v_line.x * c - v_line.y * s,
      v_line.x * s + v_line.y * c);
  }

  const cv::Point2d v_red = red_centroid_roi - base;
  const double v_line_norm = std::max(1e-6, std::hypot(v_line.x, v_line.y));
  const double cross = v_line.x * v_red.y - v_line.y * v_red.x;
  const double signed_lat_px = cross / v_line_norm;

  if (passable_gap_enabled) {
    // Fork mode: measure contiguous unbridged white passable gap to the left & right of box base.
    if (!result.binary_mask.empty()) {
      const int bin_h = std::max(1, result.binary_mask.rows);
      const int by1 = std::clamp(box.y - ext_h + box.height + 6, 1, bin_h);
      const int band_h = std::clamp(box.height / 3, 18, 36);
      const int by0 = std::clamp(by1 - band_h, 0, by1 - 1);
      const cv::Mat base_band = result.binary_mask(cv::Rect(0, by0, roi_w, by1 - by0));
      const int col_req = std::max(1, static_cast<int>(std::ceil(static_cast<double>(base_band.rows) * 0.30)));

      auto is_col_white = [&](int cx) -> bool {
        return cv::countNonZero(base_band.col(cx)) >= col_req;
      };

      auto measure_side_gap = [&](bool pass_right, double & out_l, double & out_r) -> double {
        if (pass_right) {
          const int gl = std::clamp(box.x + box.width, 0, roi_w - 1);
          int sx = gl;
          const int sx_lim = std::min(roi_w, gl + 14);
          while (sx < sx_lim && !is_col_white(sx)) {
            sx++;
          }
          if (sx >= sx_lim) {
            out_l = static_cast<double>(gl);
            out_r = static_cast<double>(gl);
            return 0.0;
          }
          int last_good = sx;
          int miss = 0;
          for (int cx = sx; cx < roi_w; ++cx) {
            if (is_col_white(cx)) {
              last_good = cx;
              miss = 0;
            } else {
              miss++;
              if (miss >= 5) {
                break;
              }
            }
          }
          out_l = static_cast<double>(gl);
          out_r = static_cast<double>(last_good);
          return std::max(0.0, out_r - out_l);
        } else {
          const int gr = std::clamp(box.x, 0, roi_w - 1);
          int sx = gr - 1;
          const int sx_lim = std::max(0, gr - 14);
          while (sx >= sx_lim && !is_col_white(sx)) {
            sx--;
          }
          if (sx < sx_lim) {
            out_l = static_cast<double>(gr);
            out_r = static_cast<double>(gr);
            return 0.0;
          }
          int last_good = sx;
          int miss = 0;
          for (int cx = sx; cx >= 0; --cx) {
            if (is_col_white(cx)) {
              last_good = cx;
              miss = 0;
            } else {
              miss++;
              if (miss >= 5) {
                break;
              }
            }
          }
          out_l = static_cast<double>(last_good);
          out_r = static_cast<double>(gr);
          return std::max(0.0, out_r - out_l);
        }
      };

      g_red_avoid.w_left_px = measure_side_gap(false, g_red_avoid.gap_left_l, g_red_avoid.gap_left_r);
      g_red_avoid.w_right_px = measure_side_gap(true, g_red_avoid.gap_right_l, g_red_avoid.gap_right_r);
    }

    if (!use_red_line &&
        std::max(g_red_avoid.w_left_px, g_red_avoid.w_right_px) >= 35.0 &&
        std::abs(g_red_avoid.w_right_px - g_red_avoid.w_left_px) >= 18.0)
    {
      side_sign = (g_red_avoid.w_right_px > g_red_avoid.w_left_px) ? -1.0 : 1.0;
    } else if (use_red_line || std::abs(signed_lat_px) < 25.0) {
      bool clearance_decided = false;
      if (!result.road_mask.empty()) {
        const int road_h = std::max(1, result.road_mask.rows);
        const int oy0 = std::clamp(box.y - ext_h, 0, road_h - 1);
        const int oy1 = std::clamp(box.y + box.height - ext_h, oy0 + 1, road_h);
        const cv::Mat oband = result.road_mask(cv::Rect(0, oy0, roi_w, oy1 - oy0));
        const int min_px = std::max(1, static_cast<int>(static_cast<double>(oband.rows) * 0.25));
        int road_l = -1;
        int road_r = -1;
        for (int x = 0; x < roi_w; ++x) {
          if (cv::countNonZero(oband.col(x)) >= min_px) {
            if (road_l < 0) {
              road_l = x;
            }
            road_r = x;
          }
        }
        if (road_l >= 0 && (road_r - road_l) >= 40) {
          const double left_clear = std::max(0.0, static_cast<double>(box.x - road_l));
          const double right_clear = std::max(0.0, static_cast<double>(road_r - (box.x + box.width)));
          if (std::abs(right_clear - left_clear) >= 16.0) {
            side_sign = (right_clear > left_clear) ? -1.0 : 1.0;
            clearance_decided = true;
          }
        }
      }
      if (!clearance_decided) {
        const double left_space = static_cast<double>(box.x);
        const double right_space = static_cast<double>(roi_w - (box.x + box.width));
        if (right_space > left_space + 10.0) {
          side_sign = -1.0;
        } else if (left_space > right_space + 10.0) {
          side_sign = 1.0;
        } else {
          const int fallback_direction =
            static_cast<int>(this->get_parameter("red_line_fallback_direction").as_int());
          side_sign = fallback_direction >= 0 ? 1.0 : -1.0;
        }
      }
    } else {
      side_sign = cross >= 0.0 ? 1.0 : -1.0;
    }
  } else {
    // Ring mode: 17:05 + OPT3 one_side_dead_end outer-cone clearance protection.
    // Sample the ground-contact base strip (~20 px) on road_mask instead of the full cone height,
    // so tall cones reaching the top of ROI are not polluted by background white walls/floors.
    bool clearance_decided = false;
    double left_clear = -1.0;
    double right_clear = -1.0;
    int road_l = -1;
    int road_r = -1;
    const int base_y = box.y + box.height - ext_h;
    if (!result.road_mask.empty() && base_y > 4) {
      const int road_h = std::max(1, result.road_mask.rows);
      const int oy1 = std::clamp(base_y, 1, road_h);
      const int oy0 = std::clamp(oy1 - 20, 0, oy1 - 1);
      const cv::Mat oband = result.road_mask(cv::Rect(0, oy0, roi_w, oy1 - oy0));
      const int min_px = std::max(1, static_cast<int>(static_cast<double>(oband.rows) * 0.30));
      for (int x = 0; x < roi_w; ++x) {
        if (cv::countNonZero(oband.col(x)) >= min_px) {
          if (road_l < 0) {
            road_l = x;
          }
          road_r = x;
        }
      }
      if (road_l >= 0 && (road_r - road_l) >= 40) {
        left_clear = std::max(0.0, static_cast<double>(box.x - road_l));
        right_clear = std::max(0.0, static_cast<double>(road_r - (box.x + box.width)));
      }
    }

    // Only treat a narrow side clearance as a true dead end when that road boundary
    // is visible inside the camera frame (not cut off at x=0 or x=roi_w-1 on sharp curves).
    const bool left_bounded = (road_l > 6) && (box.x > 6);
    const bool right_bounded =
      (road_r >= 0) && (road_r < roi_w - 7) && ((box.x + box.width) < roi_w - 6);
    const bool left_dead =
      left_bounded &&
      (left_clear >= 0.0 && right_clear >= 0.0) &&
      (left_clear < 35.0) &&
      (right_clear >= std::max(60.0, 2.5 * left_clear));
    const bool right_dead =
      right_bounded &&
      (left_clear >= 0.0 && right_clear >= 0.0) &&
      (right_clear < 35.0) &&
      (left_clear >= std::max(60.0, 2.5 * right_clear));
    const bool one_side_dead_end = left_dead || right_dead;

    if (one_side_dead_end) {
      side_sign = (right_clear > left_clear) ? -1.0 : 1.0;
      clearance_decided = true;
      g_red_avoid.dead_end_decided = true;
      g_red_avoid.dead_end_dir = (side_sign < 0.0) ? -1 : 1;
    } else if (use_red_line || (std::abs(signed_lat_px) < 25.0 && left_bounded && right_bounded)) {
      if (left_clear >= 0.0 && right_clear >= 0.0 && std::abs(right_clear - left_clear) >= 16.0) {
        side_sign = (right_clear > left_clear) ? -1.0 : 1.0;
        clearance_decided = true;
      }
      if (!clearance_decided) {
        const double left_space = static_cast<double>(box.x);
        const double right_space = static_cast<double>(roi_w - (box.x + box.width));
        if (right_space > left_space + 10.0) {
          side_sign = -1.0;
        } else if (left_space > right_space + 10.0) {
          side_sign = 1.0;
        } else {
          const int fallback_direction =
            static_cast<int>(this->get_parameter("red_line_fallback_direction").as_int());
          side_sign = fallback_direction >= 0 ? 1.0 : -1.0;
        }
      }
    } else {
      side_sign = cross >= 0.0 ? 1.0 : -1.0;
    }
  }

  red_centroid_img = cv::Point2d(
    red_centroid_roi.x, red_centroid_roi.y + static_cast<double>(roi_top));
  const cv::Point2d red_bottom_img(
    red_bottom_roi.x, red_bottom_roi.y + static_cast<double>(roi_top));
  div_base_img = cv::Point2d(
    base.x, base.y + static_cast<double>(roi_top));
  const cv::Point2d rotated_target = base + v_line;
  div_target_img = cv::Point2d(
    rotated_target.x, rotated_target.y + static_cast<double>(roi_top));

  g_red_avoid.valid = true;
  g_red_avoid.is_red_line = use_red_line;
  g_red_avoid.is_red_zone = use_red_zone;
  g_red_avoid.bbox_img = cv::Rect(box.x, box.y + roi_top, box.width, box.height);
  g_red_avoid.center_img = red_centroid_img;
  g_red_avoid.bottom_img = red_bottom_img;
  g_red_avoid.cone_base_left_u = static_cast<double>(box.x);
  g_red_avoid.cone_base_right_u = static_cast<double>(box.x + box.width);
  if (!use_red_line && !use_red_zone) {
    size_t mc = 0U;
    g_red_avoid.multi_cones[mc].seen = true;
    g_red_avoid.multi_cones[mc].cone_u = red_bottom_img.x;
    g_red_avoid.multi_cones[mc].cone_v = red_bottom_img.y;
    g_red_avoid.multi_cones[mc].cone_left_u = g_red_avoid.cone_base_left_u;
    g_red_avoid.multi_cones[mc].cone_right_u = g_red_avoid.cone_base_right_u;
    mc++;
    for (const auto & cand : candidates) {
      if (mc >= g_red_avoid.multi_cones.size()) break;
      if (cand.is_line || cand.is_zone || cand.box == box) continue;
      g_red_avoid.multi_cones[mc].seen = true;
      g_red_avoid.multi_cones[mc].cone_u =
        static_cast<double>(cand.box.x) + 0.5 * static_cast<double>(cand.box.width);
      g_red_avoid.multi_cones[mc].cone_v =
        static_cast<double>(cand.box.y + cand.box.height + roi_top);
      g_red_avoid.multi_cones[mc].cone_left_u = static_cast<double>(cand.box.x);
      g_red_avoid.multi_cones[mc].cone_right_u = static_cast<double>(cand.box.x + cand.box.width);
      mc++;
    }
    g_red_avoid.num_multi_cones = mc;
  }
  if (box.height >= 4) {
    int bl = roi_w, br = -1;
    const int by0 = std::max(box.y, box.y + box.height - 4);
    const int by1 = std::min(roi_h, box.y + box.height);
    for (int y = by0; y < by1; ++y) {
      const uint8_t * rrow = mask_raw.ptr<uint8_t>(y);
      for (int x = box.x; x < box.x + box.width; ++x) {
        if (rrow[x] > 0) {
          bl = std::min(bl, x);
          br = std::max(br, x);
        }
      }
    }
    if (br > bl) {
      g_red_avoid.cone_base_left_u = static_cast<double>(bl);
      g_red_avoid.cone_base_right_u = static_cast<double>(br);
    }
  }

  // Extract contiguous white-lane edges at cone base row for ground homography projection,
  // bridging solely across the cone footprint so white background walls outside the black tape are excluded.
  if (!result.road_mask.empty()) {
    const int road_h = std::max(1, result.road_mask.rows);
    const int base_y = box.y + box.height - ext_h;
    const int oy1 = std::clamp(base_y, 12, road_h);
    const int oy0 = std::clamp(oy1 - 20, 0, oy1 - 1);
    const cv::Mat oband = result.road_mask(cv::Rect(0, oy0, roi_w, oy1 - oy0));
    const int min_px = std::max(1, static_cast<int>(static_cast<double>(oband.rows) * 0.25));
    std::vector<uint8_t> passable(static_cast<std::size_t>(roi_w), 0U);
    for (int x = 0; x < roi_w; ++x) {
      if (cv::countNonZero(oband.col(x)) >= min_px) {
        passable[static_cast<std::size_t>(x)] = 1U;
      }
    }
    const int cx0 = std::clamp(box.x - 4, 0, roi_w);
    const int cx1 = std::clamp(box.x + box.width + 4, cx0, roi_w);
    bool left_white_adj = false;
    bool right_white_adj = false;
    for (int x = std::max(0, cx0 - 45); x < cx0; ++x) {
      if (passable[static_cast<std::size_t>(x)] != 0U) { left_white_adj = true; break; }
    }
    for (int x = cx1; x < std::min(roi_w, cx1 + 45); ++x) {
      if (passable[static_cast<std::size_t>(x)] != 0U) { right_white_adj = true; break; }
    }
    if (left_white_adj || right_white_adj) {
      for (int x = cx0; x < cx1; ++x) {
        passable[static_cast<std::size_t>(x)] = 1U;
      }
    }

    int best_l = -1, best_r = -1;
    double best_score = 1e9;
    int run_l = -1;
    const double target_cx = line_centroid_roi.x;
    for (int x = 0; x <= roi_w; ++x) {
      const bool ok = (x < roi_w) && (passable[static_cast<std::size_t>(x)] != 0U);
      if (ok && run_l < 0) {
        run_l = x;
      } else if (!ok && run_l >= 0) {
        const int run_r = x - 1;
        if (run_r - run_l >= 18) {
          const double dist =
            (target_cx >= run_l && target_cx <= run_r) ? 0.0 :
            std::min(std::abs(target_cx - run_l), std::abs(target_cx - run_r));
          if (dist < best_score - 1.0 ||
              (std::abs(dist - best_score) < 1.0 && (run_r - run_l) > (best_r - best_l)))
          {
            best_score = dist;
            best_l = run_l;
            best_r = run_r;
          }
        }
        run_l = -1;
      }
    }
    if (best_l >= 0 && (best_r - best_l) >= 35) {
      g_red_avoid.road_edges_valid = true;
      g_red_avoid.road_left_u = static_cast<double>(best_l);
      g_red_avoid.road_right_u = static_cast<double>(best_r);
      g_red_avoid.road_left_bounded = (best_l > 6);
      g_red_avoid.road_right_bounded = (best_r < roi_w - 7);
    }
  }
  g_red_avoid.aspect_ratio = aspect_ratio;
  g_red_avoid.contour_area_ratio = contour_area_ratio;
  g_red_avoid.bottom_ratio = chosen.bottom_ratio;
  g_red_avoid.effective_near_ratio = chosen.eff_near_ratio;

  return true;
}

std::string LineFollowerNode::state_to_string(TrackState state) const
{
  switch (state) {
    case TrackState::TRACKING:
      return "tracking";
    case TrackState::YELLOW_LINE_DETECTED:
      return "yellow_line_detected";
    case TrackState::LOST:
    default:
      return "lost";
  }
}

void LineFollowerNode::publish_cmd_vel(
  double linear_speed, double yaw_rate, bool publish_stop, bool publish_avoid)
{
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear_speed;
  cmd.angular.z = yaw_rate;
  cmd_vel_pub_->publish(cmd);

  // Yellow stop topic has highest mux priority. Reverse braking also uses it so
  // the temporary pulse cannot be overwritten by the normal follower command.
  if (stop_pub_ && publish_stop) {
    stop_pub_->publish(cmd);
  } else if (avoid_pub_ && publish_avoid) {
    avoid_pub_->publish(cmd);
  }
}

void LineFollowerNode::publish_state(TrackState state)
{
  std_msgs::msg::String msg;
  msg.data = state_to_string(state);
  state_pub_->publish(msg);
}

void LineFollowerNode::publish_centroid(double norm_x, double norm_y)
{
  if (!centroid_pub_) {
    return;
  }
  geometry_msgs::msg::Point msg;
  msg.x = norm_x;
  msg.y = norm_y;
  centroid_pub_->publish(msg);
}

void LineFollowerNode::publish_debug_image(
  const sensor_msgs::msg::Image::ConstSharedPtr & source,
  const cv::Mat & frame_bgr,
  const ProcessingResult & result) const
{
  if (!debug_enabled_ || result.binary_mask.empty()) {
    return;
  }

  cv::Mat overlay = frame_bgr.clone();
  cv::Mat mask_color;
  cv::cvtColor(result.binary_mask, mask_color, cv::COLOR_GRAY2BGR);

  cv::Mat blended;
  cv::addWeighted(result.roi_bgr, 0.6, mask_color, 0.4, 0.0, blended);

  blended.copyTo(
    overlay(cv::Rect(
      0,
      result.roi_top,
      result.roi_bgr.cols,
      result.roi_bgr.rows)));

  // 只有白色巡线有效时才绘制道路框、目标红点和分界线。
  if (result.line_detected) {
    if (result.bounding_box.width > 0 && result.bounding_box.height > 0) {
      cv::rectangle(
        overlay,
        cv::Rect(
          result.bounding_box.x,
          result.bounding_box.y + result.roi_top,
          result.bounding_box.width,
          result.bounding_box.height),
        cv::Scalar(0, 255, 0),
        2);
    }

    const cv::Point centroid(
      static_cast<int>(result.centroid.x),
      static_cast<int>(result.centroid.y) + result.roi_top);

    // 红点 = 新的“局部前视白色通道中心”目标点
    cv::circle(overlay, centroid, 8, cv::Scalar(0, 0, 255), -1);

    cv::line(
      overlay,
      cv::Point(overlay.cols / 2, result.roi_top),
      cv::Point(overlay.cols / 2, result.roi_bottom),
      cv::Scalar(0, 255, 255),
      2);

    // 底部中心 -> 当前巡线目标点
    cv::Point2d base(
      static_cast<double>(frame_bgr.cols) * 0.5,
      static_cast<double>(result.roi_bottom));

    cv::Point2d v_line(
      static_cast<double>(result.centroid.x) - base.x,
      static_cast<double>(result.centroid.y + result.roi_top) - base.y);

    if (red_divider_angle_rad_ != 0.0) {
      const double angle =
        v_line.x >= 0.0 ? red_divider_angle_rad_ : -red_divider_angle_rad_;
      const double c = std::cos(angle);
      const double s = std::sin(angle);
      v_line = cv::Point2d(
        v_line.x * c - v_line.y * s,
        v_line.x * s + v_line.y * c);
    }

    const cv::Point2d target = base + v_line;
    cv::line(overlay, base, target, cv::Scalar(0, 255, 255), 2);

    // 当前帧红锥调试信息。
    if (last_red_overlay_valid_ && g_red_avoid.valid) {
      cv::rectangle(
        overlay,
        g_red_avoid.bbox_img,
        cv::Scalar(0, 0, 255),
        2);

      cv::circle(
        overlay,
        g_red_avoid.center_img,
        6,
        cv::Scalar(0, 0, 255),
        -1);

      // 红锥底部中心：用黄色点表示实际用于近远判断的位置。
      cv::circle(
        overlay,
        g_red_avoid.bottom_img,
        6,
        cv::Scalar(0, 255, 255),
        -1);

      char red_text[200];
      std::snprintf(
        red_text,
        sizeof(red_text),
        "%s bottom=%.2f risk=%.2f area=%.4f %s%s",
        g_red_avoid.is_red_line ? "RED_LINE" : (g_red_avoid.is_red_zone ? "RED_ZONE" : "CONE"),
        g_red_avoid.bottom_ratio,
        g_red_avoid.risk,
        g_red_avoid.contour_area_ratio,
        g_red_avoid.in_corridor ? "IN_PATH " : "OUT_PATH ",
        g_red_avoid.very_close ? "VERY_CLOSE" : "");

      cv::putText(
        overlay,
        red_text,
        cv::Point(10, 90),
        cv::FONT_HERSHEY_SIMPLEX,
        0.50,
        cv::Scalar(0, 0, 255),
        2);
    }

    // 横向红色停车线单独标记；它同样会进入避障，但不会停车。
    if (g_red_avoid.red_line_detected) {
      cv::rectangle(
        overlay,
        g_red_avoid.red_line_bbox_img,
        cv::Scalar(255, 0, 255),
        2);

      cv::putText(
        overlay,
        "RED LINE AVOID",
        cv::Point(
          g_red_avoid.red_line_bbox_img.x,
          std::max(
            20,
            g_red_avoid.red_line_bbox_img.y - 5)),
        cv::FONT_HERSHEY_SIMPLEX,
        0.50,
        cv::Scalar(255, 0, 255),
        2);
    }
  }

  if (this->get_parameter("enable_continuous_curve_assist").as_bool()) {
    const char * curve_mode =
      g_curve_assist.reverse_curve_active ? "REV_CURVE" : "NORMAL";
    char curve_text[160];
    std::snprintf(
      curve_text, sizeof(curve_text),
      "%s near=%+.2f far=%+.2f level=%.2f",
      curve_mode, g_curve_assist.near_error, g_curve_assist.far_error,
      g_curve_assist.curve_level);
    cv::putText(
      overlay, curve_text, cv::Point(10, 60),
      cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 0), 2);
  }

  if (result.yellow_line_detected) {
    cv::putText(
      overlay,
      "YELLOW LINE DETECTED!",
      cv::Point(10, 30),
      cv::FONT_HERSHEY_SIMPLEX,
      1.0,
      cv::Scalar(0, 255, 255),
      2);
  }

  cv_bridge::CvImage debug_image;
  debug_image.header = source->header;
  debug_image.encoding = "bgr8";
  debug_image.image = overlay;

  debug_pub_.publish(debug_image.toImageMsg());
}

double LineFollowerNode::clamp(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(value, max_value));
}

}  // namespace line_follower

