// ros2_control용 swerve 구동 컨트롤러.
//   입력  /cmd_vel (geometry_msgs/Twist, use_stamped_vel이면 TwistStamped)
//   출력  조향 조인트 position [rad], 바퀴 조인트 velocity [rad/s]
//   발행  /odom (nav_msgs/Odometry), /tf (odom → base_link, enable_odom_tf)
// 실물(airo_swerve_base)과 mock 하드웨어가 같은 컨트롤러를 쓴다.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "airo_swerve_control/swerve_kinematics.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace airo_swerve_control
{

class SwerveDriveController : public controller_interface::ControllerInterface
{
public:
  SwerveDriveController();

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Command
  {
    Twist2D twist;
    rclcpp::Time received;
  };

  void store_command(double vx, double vy, double wz);
  void update_odometry(const rclcpp::Time & time, double dt);
  void publish_odometry(const rclcpp::Time & time);

  // 파라미터
  std::vector<std::string> steering_joints_;
  std::vector<std::string> wheel_joints_;
  double wheel_radius_{0.103};
  double max_steering_rate_{6.283};
  double cmd_vel_timeout_{0.5};
  bool cosine_scaling_{true};
  double max_scrub_speed_{0.05};
  bool use_position_odometry_{true};
  bool enable_odom_tf_{true};
  std::string odom_frame_id_;
  std::string base_frame_id_;
  double publish_period_{0.02};
  std::vector<double> pose_covariance_;
  std::vector<double> twist_covariance_;
  TwistLimits twist_limits_;
  std::unique_ptr<SwerveKinematics> kinematics_;

  // 인터페이스 인덱스 (command_interfaces_/state_interfaces_ 안의 위치)
  std::vector<std::size_t> cmd_steer_idx_, cmd_wheel_idx_;
  std::vector<std::size_t> state_steer_idx_, state_wheel_pos_idx_, state_wheel_vel_idx_;

  // 상태
  realtime_tools::RealtimeBuffer<std::shared_ptr<Command>> command_buffer_;
  Twist2D last_twist_;                 // 가속도 제한 후 마지막 명령
  std::vector<double> steering_target_;   // 각도 최적화 결과 (슬루 전)
  std::vector<double> steering_output_;   // 조향 속도 제한을 거친 실제 출력
  std::vector<double> steering_meas_;     // 이번 주기 조향 측정값
  std::vector<double> prev_steering_meas_;
  std::vector<double> prev_wheel_pos_;
  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0};
  Twist2D odom_twist_;
  rclcpp::Time last_publish_time_;
  bool first_update_{true};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_sub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> odom_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>> tf_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_raw_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_raw_pub_;
};

}  // namespace airo_swerve_control
