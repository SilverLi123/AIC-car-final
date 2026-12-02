#include <algorithm>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

#include "line_follower/cmd_mux_smoother.hpp"

class CmdMuxNode : public rclcpp::Node
{
public:
  CmdMuxNode()
  : Node("cmd_mux_node")
  {
    stop_topic_ =
      this->declare_parameter<std::string>("stop_topic", "/cmd_vel_stop");
    stop_timeout_ =
      this->declare_parameter<double>("stop_timeout", 0.15);

    avoid_topic_ =
      this->declare_parameter<std::string>("avoid_topic", "/cmd_vel_avoid");
    avoid_timeout_ =
      this->declare_parameter<double>("avoid_timeout", 0.12);

    high_topic_ =
      this->declare_parameter<std::string>("high_topic", "/cmd_vel_detection");
    high_timeout_ =
      this->declare_parameter<double>("high_timeout", 0.12);
    high_avoid_blend_weight_ = std::clamp(
      this->declare_parameter<double>("high_avoid_blend_weight", 0.0), 0.0, 0.8);

    low_topic_ =
      this->declare_parameter<std::string>("low_topic", "/cmd_vel_follower");

    output_topic_ =
      this->declare_parameter<std::string>("output_topic", "/cmd_vel");

    // 兼容历史参数文件里残留的 session_cooldown 字段
    this->declare_parameter<double>("session_cooldown", 2.0);

    handoff_duration_sec_ = std::max(
      0.0, this->declare_parameter<double>("handoff_duration_sec", 0.0));
    handoff_linear_slew_rate_ = std::max(
      0.0, this->declare_parameter<double>("handoff_linear_slew_rate", 0.0));
    handoff_angular_slew_rate_ = std::max(
      0.0, this->declare_parameter<double>("handoff_angular_slew_rate", 0.0));
    smoother_.set_config(line_follower::MuxSmootherConfig{
      handoff_duration_sec_, handoff_linear_slew_rate_, handoff_angular_slew_rate_});

    const auto now = this->now();
    last_stop_time_ = now;
    last_avoid_time_ = now;
    last_high_time_ = now;

    has_stop_ = false;
    has_avoid_ = false;
    has_high_ = false;

    stop_sub_ =
      this->create_subscription<geometry_msgs::msg::Twist>(
        stop_topic_, rclcpp::QoS(10),
        std::bind(&CmdMuxNode::stop_callback, this, std::placeholders::_1));

    avoid_sub_ =
      this->create_subscription<geometry_msgs::msg::Twist>(
        avoid_topic_, rclcpp::QoS(10),
        std::bind(&CmdMuxNode::avoid_callback, this, std::placeholders::_1));

    high_sub_ =
      this->create_subscription<geometry_msgs::msg::Twist>(
        high_topic_, rclcpp::QoS(10),
        std::bind(&CmdMuxNode::high_callback, this, std::placeholders::_1));

    low_sub_ =
      this->create_subscription<geometry_msgs::msg::Twist>(
        low_topic_, rclcpp::QoS(10),
        std::bind(&CmdMuxNode::low_callback, this, std::placeholders::_1));

    pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(output_topic_, 10);

    RCLCPP_INFO(
      get_logger(),
      "Cmd mux: stop='%s'(%.2fs) > avoid/high blend=%.2f > avoid='%s'(%.2fs) > "
      "high='%s'(%.2fs) > low='%s' -> output='%s' (handoff=%.2fs lin=%.2f ang=%.2f)",
      stop_topic_.c_str(), stop_timeout_, high_avoid_blend_weight_,
      avoid_topic_.c_str(), avoid_timeout_,
      high_topic_.c_str(), high_timeout_,
      low_topic_.c_str(), output_topic_.c_str(),
      handoff_duration_sec_, handoff_linear_slew_rate_, handoff_angular_slew_rate_);
  }

private:
  bool stop_active(const rclcpp::Time & now) const
  {
    return has_stop_ && (now - last_stop_time_).seconds() <= stop_timeout_;
  }

  bool avoid_active(const rclcpp::Time & now) const
  {
    return has_avoid_ && (now - last_avoid_time_).seconds() <= avoid_timeout_;
  }

  bool high_active(const rclcpp::Time & now) const
  {
    return has_high_ && (now - last_high_time_).seconds() <= high_timeout_;
  }

  // 第一优先级：黄线停车 / 反向制动 / 暂停零速
  void stop_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_stop_msg_ = *msg;
    last_stop_time_ = this->now();
    has_stop_ = true;
    publish_smoothed(line_follower::MuxSource::Stop, last_stop_time_, *msg);
  }

  // Update the active source and publish the current arbitration result.
  void avoid_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_avoid_msg_ = *msg;
    last_avoid_time_ = this->now();
    has_avoid_ = true;
    publish_selected(last_avoid_time_);
  }

  void high_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_high_msg_ = *msg;
    last_high_time_ = this->now();
    has_high_ = true;
    publish_selected(last_high_time_);
  }

  void low_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    publish_selected(this->now(), msg.get());
  }

  // During a digit pass, preserve the digit target while applying a bounded
  // portion of the red-avoidance command. A stop command still wins outright.
  void publish_selected(
    const rclcpp::Time & now,
    const geometry_msgs::msg::Twist * low_fallback = nullptr)
  {
    if (stop_active(now)) {
      publish_smoothed(line_follower::MuxSource::Stop, now, last_stop_msg_);
      return;
    }
    if (avoid_active(now) && high_active(now)) {
      if (high_avoid_blend_weight_ > 0.0) {
        geometry_msgs::msg::Twist combined = last_high_msg_;
        const double high_speed = std::max(0.0, last_high_msg_.linear.x);
        const double avoid_speed = std::max(0.0, last_avoid_msg_.linear.x);
        combined.linear.x = std::min(high_speed, avoid_speed);
        combined.angular.z =
          (1.0 - high_avoid_blend_weight_) * last_high_msg_.angular.z +
          high_avoid_blend_weight_ * last_avoid_msg_.angular.z;
        publish_smoothed(line_follower::MuxSource::Blend, now, combined);
      } else {
        publish_smoothed(line_follower::MuxSource::Avoid, now, last_avoid_msg_);
      }
      return;
    }
    if (avoid_active(now)) {
      publish_smoothed(line_follower::MuxSource::Avoid, now, last_avoid_msg_);
      return;
    }
    if (high_active(now)) {
      publish_smoothed(line_follower::MuxSource::High, now, last_high_msg_);
      return;
    }
    if (low_fallback != nullptr) {
      publish_smoothed(line_follower::MuxSource::Low, now, *low_fallback);
    }
  }

  void publish_smoothed(
    line_follower::MuxSource source,
    const rclcpp::Time & now,
    const geometry_msgs::msg::Twist & raw_msg)
  {
    if (!pub_) {
      return;
    }
    geometry_msgs::msg::Twist out = raw_msg;
    const auto smoothed = smoother_.apply(source, now.seconds(), raw_msg.linear.x, raw_msg.angular.z);
    out.linear.x = smoothed.linear_x;
    out.angular.z = smoothed.angular_z;
    pub_->publish(out);
  }

  std::string stop_topic_;
  std::string avoid_topic_;
  std::string high_topic_;
  std::string low_topic_;
  std::string output_topic_;

  double stop_timeout_{0.15};
  double avoid_timeout_{0.12};
  double high_timeout_{0.12};
  double high_avoid_blend_weight_{0.0};
  double handoff_duration_sec_{0.0};
  double handoff_linear_slew_rate_{0.0};
  double handoff_angular_slew_rate_{0.0};
  line_follower::CmdMuxSmoother smoother_{};

  rclcpp::Time last_stop_time_;
  rclcpp::Time last_avoid_time_;
  rclcpp::Time last_high_time_;

  bool has_stop_{false};
  bool has_avoid_{false};
  bool has_high_{false};

  geometry_msgs::msg::Twist last_stop_msg_;
  geometry_msgs::msg::Twist last_avoid_msg_;
  geometry_msgs::msg::Twist last_high_msg_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr stop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr avoid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr high_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr low_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdMuxNode>());
  rclcpp::shutdown();
  return 0;
}
