#include "airo_swerve_control/swerve_drive_controller.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace airo_swerve_control
{
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;

namespace
{
template<typename LoanedT>
bool find_index(
  const std::vector<LoanedT> & interfaces, const std::string & name, std::size_t & out)
{
  for (std::size_t i = 0; i < interfaces.size(); ++i) {
    if (interfaces[i].get_name() == name) {
      out = i;
      return true;
    }
  }
  return false;
}
}  // namespace

SwerveDriveController::SwerveDriveController() = default;

CallbackReturn SwerveDriveController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("steering_joints", std::vector<std::string>{});
    auto_declare<std::vector<std::string>>("wheel_joints", std::vector<std::string>{});
    auto_declare<std::vector<double>>("module_x", std::vector<double>{});
    auto_declare<std::vector<double>>("module_y", std::vector<double>{});
    auto_declare<double>("wheel_radius", 0.103);
    auto_declare<double>("steering_min", -M_PI);
    auto_declare<double>("steering_max", M_PI);
    auto_declare<double>("max_wheel_speed", 2.0);
    auto_declare<double>("max_steering_rate", 2.0 * M_PI);
    auto_declare<bool>("cosine_scaling", true);
    auto_declare<double>("steering_hold_speed", 0.05);
    auto_declare<double>("max_scrub_speed", 0.05);
    auto_declare<double>("unwind_speed", 0.10);
    auto_declare<bool>("unwind_to_center", true);
    auto_declare<double>("linear.max_velocity", 0.8);
    auto_declare<double>("linear.max_acceleration", 1.0);
    auto_declare<double>("angular.max_velocity", 1.2);
    auto_declare<double>("angular.max_acceleration", 2.0);
    auto_declare<double>("cmd_vel_timeout", 0.5);
    auto_declare<std::string>("cmd_vel_topic", "/cmd_vel");
    auto_declare<bool>("use_stamped_vel", false);
    auto_declare<std::string>("odom_topic", "/odom");
    auto_declare<std::string>("odom_frame_id", "odom");
    auto_declare<std::string>("base_frame_id", "base_link");
    auto_declare<bool>("enable_odom_tf", true);
    auto_declare<std::string>("odom_source", "position");
    auto_declare<double>("publish_rate", 50.0);
    auto_declare<std::vector<double>>(
      "pose_covariance_diagonal", std::vector<double>{0.001, 0.001, 1e6, 1e6, 1e6, 0.01});
    auto_declare<std::vector<double>>(
      "twist_covariance_diagonal", std::vector<double>{0.001, 0.001, 1e6, 1e6, 1e6, 0.01});
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "파라미터 선언 실패: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration SwerveDriveController::command_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : steering_joints_) {
    cfg.names.push_back(j + "/" + HW_IF_POSITION);
  }
  for (const auto & j : wheel_joints_) {
    cfg.names.push_back(j + "/" + HW_IF_VELOCITY);
  }
  return cfg;
}

InterfaceConfiguration SwerveDriveController::state_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : steering_joints_) {
    cfg.names.push_back(j + "/" + HW_IF_POSITION);
  }
  for (const auto & j : wheel_joints_) {
    cfg.names.push_back(j + "/" + HW_IF_POSITION);
    cfg.names.push_back(j + "/" + HW_IF_VELOCITY);
  }
  return cfg;
}

CallbackReturn SwerveDriveController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  steering_joints_ = node->get_parameter("steering_joints").as_string_array();
  wheel_joints_ = node->get_parameter("wheel_joints").as_string_array();
  const auto xs = node->get_parameter("module_x").as_double_array();
  const auto ys = node->get_parameter("module_y").as_double_array();
  const std::size_t n = steering_joints_.size();
  if (n < 2 || wheel_joints_.size() != n || xs.size() != n || ys.size() != n) {
    RCLCPP_ERROR(
      node->get_logger(),
      "steering_joints(%zu), wheel_joints(%zu), module_x(%zu), module_y(%zu)의 크기가 같고 2 이상이어야 한다",
      n, wheel_joints_.size(), xs.size(), ys.size());
    return CallbackReturn::ERROR;
  }
  wheel_radius_ = node->get_parameter("wheel_radius").as_double();
  if (wheel_radius_ <= 0.0) {
    RCLCPP_ERROR(node->get_logger(), "wheel_radius는 양수여야 한다");
    return CallbackReturn::ERROR;
  }
  KinematicsLimits lim;
  lim.steering_min = node->get_parameter("steering_min").as_double();
  lim.steering_max = node->get_parameter("steering_max").as_double();
  lim.max_wheel_speed = node->get_parameter("max_wheel_speed").as_double();
  lim.steering_hold_speed = node->get_parameter("steering_hold_speed").as_double();
  lim.unwind_speed = node->get_parameter("unwind_speed").as_double();
  lim.unwind_to_center = node->get_parameter("unwind_to_center").as_bool();
  if (lim.steering_hold_speed < 0.0) {
    RCLCPP_ERROR(node->get_logger(), "steering_hold_speed는 0 이상이어야 한다 (0 = 끔)");
    return CallbackReturn::ERROR;
  }
  std::vector<ModulePosition> modules;
  for (std::size_t i = 0; i < n; ++i) {
    modules.push_back({xs[i], ys[i]});
  }
  try {
    kinematics_ = std::make_unique<SwerveKinematics>(modules, lim);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "기구학 설정 오류: %s", e.what());
    return CallbackReturn::ERROR;
  }
  max_steering_rate_ = node->get_parameter("max_steering_rate").as_double();
  cosine_scaling_ = node->get_parameter("cosine_scaling").as_bool();
  max_scrub_speed_ = node->get_parameter("max_scrub_speed").as_double();
  twist_limits_.max_linear_velocity = node->get_parameter("linear.max_velocity").as_double();
  twist_limits_.max_linear_acceleration = node->get_parameter("linear.max_acceleration").as_double();
  twist_limits_.max_angular_velocity = node->get_parameter("angular.max_velocity").as_double();
  twist_limits_.max_angular_acceleration = node->get_parameter("angular.max_acceleration").as_double();
  cmd_vel_timeout_ = node->get_parameter("cmd_vel_timeout").as_double();
  odom_frame_id_ = node->get_parameter("odom_frame_id").as_string();
  base_frame_id_ = node->get_parameter("base_frame_id").as_string();
  enable_odom_tf_ = node->get_parameter("enable_odom_tf").as_bool();
  const auto source = node->get_parameter("odom_source").as_string();
  if (source != "position" && source != "velocity") {
    RCLCPP_ERROR(node->get_logger(), "odom_source는 position 또는 velocity: '%s'", source.c_str());
    return CallbackReturn::ERROR;
  }
  use_position_odometry_ = source == "position";
  const double rate = node->get_parameter("publish_rate").as_double();
  publish_period_ = rate > 0.0 ? 1.0 / rate : 0.0;
  pose_covariance_ = node->get_parameter("pose_covariance_diagonal").as_double_array();
  twist_covariance_ = node->get_parameter("twist_covariance_diagonal").as_double_array();
  if (pose_covariance_.size() != 6 || twist_covariance_.size() != 6) {
    RCLCPP_ERROR(node->get_logger(), "공분산 대각 성분은 6개여야 한다");
    return CallbackReturn::ERROR;
  }

  const auto cmd_topic = node->get_parameter("cmd_vel_topic").as_string();
  if (node->get_parameter("use_stamped_vel").as_bool()) {
    cmd_stamped_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_topic, rclcpp::SystemDefaultsQoS(),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        store_command(msg->twist.linear.x, msg->twist.linear.y, msg->twist.angular.z);
      });
  } else {
    cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic, rclcpp::SystemDefaultsQoS(),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        store_command(msg->linear.x, msg->linear.y, msg->angular.z);
      });
  }
  odom_raw_pub_ = node->create_publisher<nav_msgs::msg::Odometry>(
    node->get_parameter("odom_topic").as_string(), rclcpp::SystemDefaultsQoS());
  odom_pub_ = std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(odom_raw_pub_);
  tf_raw_pub_ = node->create_publisher<tf2_msgs::msg::TFMessage>("/tf", rclcpp::SystemDefaultsQoS());
  tf_pub_ = std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(tf_raw_pub_);

  auto & odom = odom_pub_->msg_;
  odom.header.frame_id = odom_frame_id_;
  odom.child_frame_id = base_frame_id_;
  for (std::size_t i = 0; i < 6; ++i) {
    odom.pose.covariance[i * 7] = pose_covariance_[i];
    odom.twist.covariance[i * 7] = twist_covariance_[i];
  }
  tf_pub_->msg_.transforms.resize(1);
  tf_pub_->msg_.transforms[0].header.frame_id = odom_frame_id_;
  tf_pub_->msg_.transforms[0].child_frame_id = base_frame_id_;

  RCLCPP_INFO(
    node->get_logger(), "swerve 컨트롤러 설정: 모듈 %zu개, 바퀴 반지름 %.3f m, odom=%s, cmd_vel=%s", n,
    wheel_radius_, source.c_str(), cmd_topic.c_str());
  return CallbackReturn::SUCCESS;
}

void SwerveDriveController::store_command(double vx, double vy, double wz)
{
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000, "유한하지 않은 cmd_vel을 버린다");
    return;
  }
  auto cmd = std::make_shared<Command>();
  cmd->twist = {vx, vy, wz};
  cmd->received = get_node()->now();
  command_buffer_.writeFromNonRT(cmd);
}

CallbackReturn SwerveDriveController::on_activate(const rclcpp_lifecycle::State &)
{
  const std::size_t n = steering_joints_.size();
  cmd_steer_idx_.assign(n, 0);
  cmd_wheel_idx_.assign(n, 0);
  state_steer_idx_.assign(n, 0);
  state_wheel_pos_idx_.assign(n, 0);
  state_wheel_vel_idx_.assign(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    const auto & s = steering_joints_[i];
    const auto & w = wheel_joints_[i];
    if (!find_index(command_interfaces_, s + "/" + HW_IF_POSITION, cmd_steer_idx_[i]) ||
      !find_index(command_interfaces_, w + "/" + HW_IF_VELOCITY, cmd_wheel_idx_[i]) ||
      !find_index(state_interfaces_, s + "/" + HW_IF_POSITION, state_steer_idx_[i]) ||
      !find_index(state_interfaces_, w + "/" + HW_IF_POSITION, state_wheel_pos_idx_[i]) ||
      !find_index(state_interfaces_, w + "/" + HW_IF_VELOCITY, state_wheel_vel_idx_[i]))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "모듈 %s/%s의 인터페이스를 찾지 못했다", s.c_str(), w.c_str());
      return CallbackReturn::ERROR;
    }
  }
  steering_target_.assign(n, 0.0);
  steering_output_.assign(n, 0.0);
  steering_meas_.assign(n, 0.0);
  prev_steering_meas_.assign(n, 0.0);
  prev_wheel_pos_.assign(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    const double meas = state_interfaces_[state_steer_idx_[i]].get_value();
    const double lo = kinematics_->limits().steering_min, hi = kinematics_->limits().steering_max;
    steering_target_[i] = std::isfinite(meas) ? std::clamp(meas, lo, hi) : 0.0;
    steering_output_[i] = steering_target_[i];
    command_interfaces_[cmd_steer_idx_[i]].set_value(steering_output_[i]);
    command_interfaces_[cmd_wheel_idx_[i]].set_value(0.0);
  }
  last_twist_ = Twist2D{};
  odom_x_ = odom_y_ = odom_yaw_ = 0.0;
  odom_twist_ = Twist2D{};
  first_update_ = true;
  command_buffer_.writeFromNonRT(nullptr);
  RCLCPP_INFO(get_node()->get_logger(), "swerve 컨트롤러 활성화");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveDriveController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (std::size_t i = 0; i < wheel_joints_.size() && i < cmd_wheel_idx_.size(); ++i) {
    command_interfaces_[cmd_wheel_idx_[i]].set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

void SwerveDriveController::update_odometry(const rclcpp::Time & time, double dt)
{
  const std::size_t n = steering_joints_.size();
  std::vector<double> steer(n), wheel_pos(n), wheel_vel(n);
  bool valid = true;
  for (std::size_t i = 0; i < n; ++i) {
    steer[i] = state_interfaces_[state_steer_idx_[i]].get_value();
    wheel_pos[i] = state_interfaces_[state_wheel_pos_idx_[i]].get_value();
    wheel_vel[i] = state_interfaces_[state_wheel_vel_idx_[i]].get_value();
    valid = valid && std::isfinite(steer[i]) && std::isfinite(wheel_pos[i]) && std::isfinite(wheel_vel[i]);
  }
  if (!valid) {
    return;
  }
  if (first_update_) {
    prev_steering_meas_ = steer;
    prev_wheel_pos_ = wheel_pos;
    first_update_ = false;
    last_publish_time_ = time;
    return;
  }
  Twist2D delta;
  if (use_position_odometry_) {
    std::vector<double> travel(n);
    for (std::size_t i = 0; i < n; ++i) {
      travel[i] = (wheel_pos[i] - prev_wheel_pos_[i]) * wheel_radius_;
    }
    delta = kinematics_->forward_displacement(prev_steering_meas_, steer, travel);
    if (dt > 0.0) {
      odom_twist_ = {delta.vx / dt, delta.vy / dt, delta.wz / dt};
    }
  } else {
    std::vector<double> speed(n);
    for (std::size_t i = 0; i < n; ++i) {
      speed[i] = wheel_vel[i] * wheel_radius_;
    }
    odom_twist_ = kinematics_->forward(steer, speed);
    delta = {odom_twist_.vx * dt, odom_twist_.vy * dt, odom_twist_.wz * dt};
  }
  // 2차 적분: 주기 중간 방향으로 차체 변위를 odom 좌표로 돌린다
  const double mid = odom_yaw_ + 0.5 * delta.wz;
  odom_x_ += delta.vx * std::cos(mid) - delta.vy * std::sin(mid);
  odom_y_ += delta.vx * std::sin(mid) + delta.vy * std::cos(mid);
  odom_yaw_ = std::atan2(std::sin(odom_yaw_ + delta.wz), std::cos(odom_yaw_ + delta.wz));
  prev_steering_meas_ = steer;
  prev_wheel_pos_ = wheel_pos;
}

void SwerveDriveController::publish_odometry(const rclcpp::Time & time)
{
  if (publish_period_ > 0.0 && (time - last_publish_time_).seconds() < publish_period_ - 1e-6) {
    return;
  }
  last_publish_time_ = time;
  const double qz = std::sin(0.5 * odom_yaw_), qw = std::cos(0.5 * odom_yaw_);
  if (odom_pub_->trylock()) {
    auto & m = odom_pub_->msg_;
    m.header.stamp = time;
    m.pose.pose.position.x = odom_x_;
    m.pose.pose.position.y = odom_y_;
    m.pose.pose.position.z = 0.0;
    m.pose.pose.orientation.x = 0.0;
    m.pose.pose.orientation.y = 0.0;
    m.pose.pose.orientation.z = qz;
    m.pose.pose.orientation.w = qw;
    m.twist.twist.linear.x = odom_twist_.vx;
    m.twist.twist.linear.y = odom_twist_.vy;
    m.twist.twist.angular.z = odom_twist_.wz;
    odom_pub_->unlockAndPublish();
  }
  if (enable_odom_tf_ && tf_pub_->trylock()) {
    auto & t = tf_pub_->msg_.transforms[0];
    t.header.stamp = time;
    t.transform.translation.x = odom_x_;
    t.transform.translation.y = odom_y_;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = qz;
    t.transform.rotation.w = qw;
    tf_pub_->unlockAndPublish();
  }
}

controller_interface::return_type SwerveDriveController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const double dt = period.seconds();
  const std::size_t n = steering_joints_.size();

  // 1) 명령 + 시간 초과 (같은 노드 시계로 비교한다: 시뮬에서는 use_sim_time)
  Twist2D target;
  auto cmd = *command_buffer_.readFromRT();
  if (cmd) {
    const double age = (get_node()->now() - cmd->received).seconds();
    if (age <= cmd_vel_timeout_) {
      target = cmd->twist;
    }
  }
  // 2) 속도·가속도 제한
  last_twist_ = limit_twist(target, last_twist_, dt, twist_limits_);
  if (std::hypot(last_twist_.vx, last_twist_.vy) < 1e-4 && std::abs(last_twist_.wz) < 1e-4) {
    last_twist_ = Twist2D{};
  }

  // 3) 오도메트리
  update_odometry(time, dt);
  publish_odometry(time);

  // 4) 역기구학: 직전 목표각 기준 각도 최적화, 느린 모듈은 조향 유지
  const auto modules = kinematics_->inverse(last_twist_, steering_target_);
  for (std::size_t i = 0; i < n; ++i) {
    steering_meas_[i] = state_interfaces_[state_steer_idx_[i]].get_value();
  }
  // 5) 동기 감속: 조향이 덜 돈 모듈(예: ±180° 끝에서 반 바퀴 되감는 중)이 옆으로 끌리는 속도가 max_scrub_speed를
  //    넘지 않게 차체 속도 전체를 같은 비율로 줄인다. 줄인 값을 last_twist_에 남겨 정렬된 뒤에는 가속 제한대로 다시 오른다
  const double scale = SwerveKinematics::misalignment_scale(modules, steering_meas_, max_scrub_speed_);
  if (scale < 1.0) {
    last_twist_.vx *= scale;
    last_twist_.vy *= scale;
    last_twist_.wz *= scale;
  }
  // 6) 조향 속도 제한 → 바퀴 속도 = 동기 감속 × 측정 조향 방향으로의 투영(코사인 스케일링)
  const double max_step = max_steering_rate_ > 0.0 ? max_steering_rate_ * dt : 1e9;
  for (std::size_t i = 0; i < n; ++i) {
    steering_target_[i] = modules[i].steering_angle;
    steering_output_[i] += std::clamp(steering_target_[i] - steering_output_[i], -max_step, max_step);
    double speed = scale * modules[i].wheel_speed;
    if (cosine_scaling_ && std::isfinite(steering_meas_[i])) {
      speed *= SwerveKinematics::cosine_scale(steering_target_[i], steering_meas_[i]);
    }
    command_interfaces_[cmd_steer_idx_[i]].set_value(steering_output_[i]);
    command_interfaces_[cmd_wheel_idx_[i]].set_value(speed / wheel_radius_);
  }
  return controller_interface::return_type::OK;
}

}  // namespace airo_swerve_control

PLUGINLIB_EXPORT_CLASS(airo_swerve_control::SwerveDriveController, controller_interface::ControllerInterface)
