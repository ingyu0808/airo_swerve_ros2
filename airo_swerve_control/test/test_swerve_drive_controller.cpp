// 컨트롤러를 이상적인 가상 플랜트(조향 = 명령, 바퀴 위치 = 명령 속도 적분)에 물려 닫힌 루프로 확인한다.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "airo_swerve_control/swerve_drive_controller.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::LoanedCommandInterface;
using hardware_interface::LoanedStateInterface;
using hardware_interface::StateInterface;

namespace
{
constexpr double kPi = 3.14159265358979323846;
const std::vector<std::string> kModules{"fl", "fr", "rl", "rr"};
}  // namespace

class ControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    ctrl_ = std::make_shared<airo_swerve_control::SwerveDriveController>();
    ASSERT_EQ(ctrl_->init("swerve_drive_controller"), controller_interface::return_type::OK);
    auto node = ctrl_->get_node();
    std::vector<std::string> steer, wheel;
    for (const auto & m : kModules) {
      steer.push_back(m + "_steering_joint");
      wheel.push_back(m + "_wheel_joint");
    }
    node->set_parameter({"steering_joints", steer});
    node->set_parameter({"wheel_joints", wheel});
    node->set_parameter({"module_x", std::vector<double>{0.293, 0.293, -0.293, -0.293}});
    node->set_parameter({"module_y", std::vector<double>{0.247955, -0.247955, 0.247955, -0.247955}});
    node->set_parameter({"cmd_vel_topic", topic_ + "/cmd_vel"});
    node->set_parameter({"odom_topic", topic_ + "/odom"});
    node->set_parameter({"publish_rate", 0.0});  // 매 주기 발행
    ASSERT_EQ(ctrl_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    for (std::size_t i = 0; i < 4; ++i) {
      cmd_ifs_.emplace_back(steer[i], "position", &steer_cmd_[i]);
    }
    for (std::size_t i = 0; i < 4; ++i) {
      cmd_ifs_.emplace_back(wheel[i], "velocity", &wheel_cmd_[i]);
    }
    for (std::size_t i = 0; i < 4; ++i) {
      state_ifs_.emplace_back(steer[i], "position", &steer_pos_[i]);
      state_ifs_.emplace_back(wheel[i], "position", &wheel_pos_[i]);
      state_ifs_.emplace_back(wheel[i], "velocity", &wheel_vel_[i]);
    }
    std::vector<LoanedCommandInterface> lc;
    for (auto & c : cmd_ifs_) {
      lc.emplace_back(c);
    }
    std::vector<LoanedStateInterface> ls;
    for (auto & s : state_ifs_) {
      ls.emplace_back(s);
    }
    ctrl_->assign_interfaces(std::move(lc), std::move(ls));
    ASSERT_EQ(ctrl_->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

    helper_ = std::make_shared<rclcpp::Node>("controller_test_helper");
    cmd_pub_ = helper_->create_publisher<geometry_msgs::msg::Twist>(topic_ + "/cmd_vel", 10);
    odom_sub_ = helper_->create_subscription<nav_msgs::msg::Odometry>(
      topic_ + "/odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr m) { odom_ = *m; });
  }

  void TearDown() override
  {
    ctrl_->get_node()->deactivate();
    ctrl_.reset();
  }

  // 실시간으로 duration 동안 100 Hz 주기를 돈다. publish면 매 주기 cmd를 보낸다.
  void run(double seconds, bool publish, double vx = 0, double vy = 0, double wz = 0)
  {
    const double dt = 0.01;
    for (int k = 0; k < static_cast<int>(seconds / dt); ++k) {
      if (publish) {
        geometry_msgs::msg::Twist t;
        t.linear.x = vx;
        t.linear.y = vy;
        t.angular.z = wz;
        cmd_pub_->publish(t);
      }
      rclcpp::spin_some(helper_);
      rclcpp::spin_some(ctrl_->get_node()->get_node_base_interface());
      sim_time_ += dt;
      ASSERT_EQ(
        ctrl_->update(rclcpp::Time(static_cast<int64_t>(sim_time_ * 1e9)), rclcpp::Duration::from_seconds(dt)),
        controller_interface::return_type::OK);
      for (std::size_t i = 0; i < 4; ++i) {  // 이상적인 플랜트
        steer_pos_[i] = steer_cmd_[i];
        wheel_vel_[i] = wheel_cmd_[i];
        wheel_pos_[i] += wheel_cmd_[i] * dt;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    rclcpp::spin_some(helper_);
  }

  double yaw() const
  {
    const auto & q = odom_.pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  std::string topic_{"/ctrl_test"};
  std::shared_ptr<airo_swerve_control::SwerveDriveController> ctrl_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  nav_msgs::msg::Odometry odom_;
  double steer_cmd_[4]{}, wheel_cmd_[4]{}, steer_pos_[4]{}, wheel_pos_[4]{}, wheel_vel_[4]{};
  std::vector<CommandInterface> cmd_ifs_;
  std::vector<StateInterface> state_ifs_;
  double sim_time_{0.0};
};

TEST_F(ControllerTest, SidewaysCommandSteersNinetyDegreesAndOdometryFollows)
{
  run(3.0, true, 0.0, 0.3, 0.0);
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(std::abs(steer_pos_[i]), kPi / 2, 1e-6);
    EXPECT_NEAR(std::abs(wheel_cmd_[i]) * 0.103, 0.3, 1e-6);
  }
  // 조향이 0°→90°로 도는 0.25 s 동안은 동기 감속으로 천천히 가며 그 사이 방향(투영)으로 조금 밀린다
  EXPECT_NEAR(odom_.pose.pose.position.x, 0.0, 0.02);
  // 가속 0.3 s 동안 손실 0.045 m, 조향 90°에 0.25 s (그동안 동기 감속) → 0.75~0.9 m
  EXPECT_GT(odom_.pose.pose.position.y, 0.75);
  EXPECT_LT(odom_.pose.pose.position.y, 0.9);
  EXPECT_NEAR(yaw(), 0.0, 1e-3);
  EXPECT_NEAR(odom_.twist.twist.linear.y, 0.3, 0.01);
}

TEST_F(ControllerTest, TimeoutStopsWheelsAndHoldsSteering)
{
  run(1.0, true, 0.0, 0.3, 0.0);
  const double held = steer_pos_[0];
  run(1.5, false);  // 0.5 s 시간 초과 + 감속
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(wheel_cmd_[i], 0.0);
  }
  EXPECT_DOUBLE_EQ(steer_pos_[0], held);
  EXPECT_NEAR(std::abs(held), kPi / 2, 1e-6);
}

TEST_F(ControllerTest, SpinInPlaceAccumulatesYawWithoutTranslation)
{
  run(2.0, true, 0.0, 0.0, 0.5);
  // 각가속 2 rad/s² → 0.25 s 동안 손실 0.0625 rad, 조향 정렬 지연까지 고려
  EXPECT_GT(yaw(), 0.8);
  EXPECT_LT(yaw(), 1.0);
  EXPECT_NEAR(odom_.pose.pose.position.x, 0.0, 0.005);
  EXPECT_NEAR(odom_.pose.pose.position.y, 0.0, 0.005);
}

TEST_F(ControllerTest, CombinedTranslationAndRotationTracksLimitedTwist)
{
  // 차체 기준 vx=0.4, wz=0.4 (반지름 1 m 원호). 가속 제한을 거친 twist를 따로 적분한 경로와 비교한다
  run(3.0, true, 0.4, 0.0, 0.4);
  airo_swerve_control::TwistLimits lim;
  airo_swerve_control::Twist2D tw;
  double x = 0, y = 0, th = 0;
  for (int k = 0; k < 300; ++k) {
    tw = airo_swerve_control::limit_twist({0.4, 0.0, 0.4}, tw, 0.01, lim);
    const double mid = th + 0.5 * tw.wz * 0.01;
    x += tw.vx * 0.01 * std::cos(mid);
    y += tw.vx * 0.01 * std::sin(mid);
    th += tw.wz * 0.01;
  }
  EXPECT_NEAR(yaw(), th, 0.03);
  EXPECT_NEAR(odom_.pose.pose.position.x, x, 0.02);
  EXPECT_NEAR(odom_.pose.pose.position.y, y, 0.02);
  EXPECT_NEAR(odom_.twist.twist.linear.x, 0.4, 0.01);
  EXPECT_NEAR(odom_.twist.twist.angular.z, 0.4, 0.01);
}

TEST_F(ControllerTest, MisalignedWheelSlowsWholeRobotInsteadOfScrubbing)
{
  // 앞왼쪽 바퀴만 90° 돌아간 상태에서 앞으로 0.4 m/s: 그 바퀴가 0°로 돌아오는 동안(0.25 s) 옆으로 끌리는 속도
  // (차체 속도 × |sin(조향 오차)|)가 max_scrub_speed(0.05) 안에 있도록 네 바퀴가 같이 느리게 간다
  ctrl_->get_node()->deactivate();
  steer_pos_[0] = steer_cmd_[0] = kPi / 2;
  ASSERT_EQ(ctrl_->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  double worst = 0.0;
  for (int k = 0; k < 40; ++k) {
    const double meas = steer_pos_[0];  // 이번 주기에 컨트롤러가 읽는 측정값
    run(0.01, true, 0.4, 0.0, 0.0);
    const double body = std::abs(wheel_cmd_[1]) * 0.103;  // 정렬된 앞오른쪽 바퀴 = 차체 속도
    worst = std::max(worst, body * std::abs(std::sin(meas)));
  }
  EXPECT_LE(worst, 0.05 + 0.01 + 1e-9);  // 한 주기 가속분(1 m/s² × 0.01 s) 여유
  EXPECT_NEAR(steer_pos_[0], 0.0, 1e-9);
  // 정렬된 뒤에는 가속 제한대로 다시 올라간다
  run(0.6, true, 0.4, 0.0, 0.0);
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(std::abs(wheel_cmd_[i]) * 0.103, 0.4, 1e-6);
  }
}
