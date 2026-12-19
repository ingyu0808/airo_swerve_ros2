#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "airo_swerve_control/swerve_kinematics.hpp"

using airo_swerve_control::KinematicsLimits;
using airo_swerve_control::limit_twist;
using airo_swerve_control::ModulePosition;
using airo_swerve_control::SwerveKinematics;
using airo_swerve_control::Twist2D;
using airo_swerve_control::TwistLimits;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kHx = 0.293, kHy = 0.247955;  // STEP 실측 (휠베이스 0.586, 트랙 0.49591)

SwerveKinematics robot(double max_wheel_speed = 2.157)
{
  KinematicsLimits lim;
  lim.max_wheel_speed = max_wheel_speed;
  return SwerveKinematics({{kHx, kHy}, {kHx, -kHy}, {-kHx, kHy}, {-kHx, -kHy}}, lim);
}

std::vector<double> angles(const std::vector<airo_swerve_control::ModuleCommand> & c)
{
  std::vector<double> a;
  for (const auto & m : c) {
    a.push_back(m.steering_angle);
  }
  return a;
}

std::vector<double> speeds(const std::vector<airo_swerve_control::ModuleCommand> & c)
{
  std::vector<double> s;
  for (const auto & m : c) {
    s.push_back(m.wheel_speed);
  }
  return s;
}
}  // namespace

TEST(SwerveKinematics, ForwardDriveKeepsWheelsStraight)
{
  auto k = robot();
  const auto c = k.inverse({0.5, 0.0, 0.0}, {0, 0, 0, 0});
  for (const auto & m : c) {
    EXPECT_NEAR(m.steering_angle, 0.0, 1e-12);
    EXPECT_NEAR(m.wheel_speed, 0.5, 1e-12);
  }
}

TEST(SwerveKinematics, BackwardDriveReversesWheelsInsteadOfTurning)
{
  auto k = robot();
  const auto c = k.inverse({-0.5, 0.0, 0.0}, {0, 0, 0, 0});
  for (const auto & m : c) {
    EXPECT_NEAR(m.steering_angle, 0.0, 1e-12);
    EXPECT_NEAR(m.wheel_speed, -0.5, 1e-12);
  }
}

TEST(SwerveKinematics, SidewaysDriveTurnsAllWheelsNinetyDegrees)
{
  auto k = robot();
  const auto c = k.inverse({0.0, 0.3, 0.0}, {0, 0, 0, 0});
  for (const auto & m : c) {
    EXPECT_NEAR(m.steering_angle, kPi / 2, 1e-12);  // 거리가 같으면 역회전하지 않는 쪽
    EXPECT_NEAR(m.wheel_speed, 0.3, 1e-12);
  }
}

TEST(SwerveKinematics, SpinInPlacePointsWheelsTangentially)
{
  auto k = robot();
  const double wz = 1.0;
  const auto c = k.inverse({0.0, 0.0, wz}, {0, 0, 0, 0});
  const double r = std::hypot(kHx, kHy);
  for (std::size_t i = 0; i < c.size(); ++i) {
    EXPECT_NEAR(std::abs(c[i].wheel_speed), r * wz, 1e-12);
    EXPECT_LE(std::abs(c[i].steering_angle), kPi / 2 + 1e-9) << "0°에서 가까운 쪽(±90° 안)을 골라야 한다";
    // 바퀴 진행 방향이 반지름에 수직
    const double dir = c[i].steering_angle + (c[i].wheel_speed < 0 ? kPi : 0.0);
    const double px = (i < 2 ? kHx : -kHx), py = (i % 2 == 0 ? kHy : -kHy);
    EXPECT_NEAR(std::cos(dir) * px + std::sin(dir) * py, 0.0, 1e-9);
    // 회전 방향(+z)과 일치: r × v 의 z 성분 > 0
    EXPECT_GT(px * std::sin(dir) - py * std::cos(dir), 0.0);
  }
}

TEST(SwerveKinematics, StopHoldsPreviousSteering)
{
  auto k = robot();
  const std::vector<double> prev{0.3, -0.2, 1.0, -1.0};
  const auto c = k.inverse({0.0, 0.0, 0.0}, prev);
  EXPECT_EQ(angles(c), prev);
  for (double s : speeds(c)) {
    EXPECT_EQ(s, 0.0);
  }
}

TEST(SwerveKinematics, InverseThenForwardRecoversTwist)
{
  auto k = robot(100.0);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::vector<double> prev{0, 0, 0, 0};
  for (int t = 0; t < 500; ++t) {
    const Twist2D tw{u(rng), u(rng), 2.0 * u(rng)};
    const auto c = k.inverse(tw, prev);
    const auto back = k.forward(angles(c), speeds(c));
    EXPECT_NEAR(back.vx, tw.vx, 1e-9);
    EXPECT_NEAR(back.vy, tw.vy, 1e-9);
    EXPECT_NEAR(back.wz, tw.wz, 1e-9);
    for (double a : angles(c)) {
      EXPECT_GE(a, -kPi - 1e-9);
      EXPECT_LE(a, kPi + 1e-9);
    }
    prev = angles(c);
  }
}

TEST(SwerveKinematics, AngleOptimizationNeverTurnsMoreThanNinetyDegreesInsideRange)
{
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-kPi, kPi);
  for (int t = 0; t < 2000; ++t) {
    const double prev = u(rng) * 0.5;  // 범위 가장자리에서 먼 경우
    const double target = u(rng);
    const auto [a, flip] = SwerveKinematics::optimize_angle(target, prev, -kPi, kPi);
    EXPECT_LE(std::abs(a - prev), kPi / 2 + SwerveKinematics::kFlipBias + 1e-9);
    const double dir = a + (flip ? kPi : 0.0);
    EXPECT_NEAR(std::cos(dir), std::cos(target), 1e-9);
    EXPECT_NEAR(std::sin(dir), std::sin(target), 1e-9);
  }
}

TEST(SwerveKinematics, AngleOptimizationStaysInsideCableRange)
{
  // 직전 170°에서 목표 −170°(=190°): 범위 밖 190° 대신 10°로 돌리고 바퀴를 역회전
  const double deg = kPi / 180.0;
  auto [a, flip] = SwerveKinematics::optimize_angle(-170 * deg, 170 * deg, -kPi, kPi);
  EXPECT_NEAR(a, 10 * deg, 1e-9);
  EXPECT_TRUE(flip);
  // 직전 100°에서 목표 110°: 그대로
  std::tie(a, flip) = SwerveKinematics::optimize_angle(110 * deg, 100 * deg, -kPi, kPi);
  EXPECT_NEAR(a, 110 * deg, 1e-9);
  EXPECT_FALSE(flip);
  // 직전 100°에서 목표 −70°: 역회전으로 110°
  std::tie(a, flip) = SwerveKinematics::optimize_angle(-70 * deg, 100 * deg, -kPi, kPi);
  EXPECT_NEAR(a, 110 * deg, 1e-9);
  EXPECT_TRUE(flip);
}

TEST(SwerveKinematics, NearTiePrefersForwardRollingDespiteNoise)
{
  // 0° 근처(측정 잡음 ±1e-4)에서 옆 이동(+90°): 모든 모듈이 같은 쪽(+90°, 정방향)을 골라야 한다
  for (const double prev : {-1e-4, 0.0, 1e-4}) {
    const auto [a, flip] = SwerveKinematics::optimize_angle(kPi / 2, prev, -kPi, kPi);
    EXPECT_NEAR(a, kPi / 2, 1e-9);
    EXPECT_FALSE(flip);
  }
  // 차이가 가중보다 크면 역회전이 맞다: 직전 0°, 목표 100° → −80° 역회전
  const double deg = kPi / 180.0;
  const auto [a, flip] = SwerveKinematics::optimize_angle(100 * deg, 0.0, -kPi, kPi);
  EXPECT_NEAR(a, -80 * deg, 1e-9);
  EXPECT_TRUE(flip);
}

TEST(SwerveKinematics, ExactHalfTurnAtRoundedLimitDoesNotSwingAround)
{
  // 설정 파일의 한계 3.14159265는 π보다 3.6e-9 작다. 직전 178°에서 목표 정확히 180°(−x 방향)면
  // 그대로 180°에 두어야 한다 (예전에는 범위 밖으로 보고 0°로 반 바퀴 돌아 역회전했다)
  const double lim = 3.14159265;
  const double deg = kPi / 180.0;
  for (const double target : {kPi, -kPi}) {
    const auto [a, flip] = SwerveKinematics::optimize_angle(target, 178 * deg, -lim, lim);
    EXPECT_NEAR(a, lim, 1e-12);
    EXPECT_FALSE(flip);
  }
  // 반대쪽 끝도 같다
  const auto [a, flip] = SwerveKinematics::optimize_angle(kPi, -178 * deg, -lim, lim);
  EXPECT_NEAR(a, -lim, 1e-12);
  EXPECT_FALSE(flip);
}

TEST(SwerveKinematics, DesaturationScalesAllWheelsEqually)
{
  auto k = robot(1.0);
  const Twist2D tw{1.5, 0.5, 2.0};
  const auto c = k.inverse(tw, {0, 0, 0, 0});
  double maxs = 0.0;
  for (double s : speeds(c)) {
    maxs = std::max(maxs, std::abs(s));
  }
  EXPECT_NEAR(maxs, 1.0, 1e-12);
  const auto back = k.forward(angles(c), speeds(c));
  const double ratio = back.vx / tw.vx;
  EXPECT_LT(ratio, 1.0);
  EXPECT_NEAR(back.vy, tw.vy * ratio, 1e-9);
  EXPECT_NEAR(back.wz, tw.wz * ratio, 1e-9);
}

TEST(SwerveKinematics, ForwardUsesLeastSquaresWhenWheelsDisagree)
{
  auto k = robot();
  // 한 바퀴만 10% 빠르면 결과는 그 사이 값
  const auto t = k.forward({0, 0, 0, 0}, {1.0, 1.0, 1.0, 1.1});
  EXPECT_NEAR(t.vx, 1.025, 1e-9);
  EXPECT_NEAR(t.vy, 0.0, 1e-9);
}

TEST(SwerveKinematics, DisplacementOdometryStraightLine)
{
  auto k = robot();
  const auto d = k.forward_displacement({kPi / 2, kPi / 2, kPi / 2, kPi / 2}, {kPi / 2, kPi / 2, kPi / 2, kPi / 2},
    {0.01, 0.01, 0.01, 0.01});
  EXPECT_NEAR(d.vx, 0.0, 1e-12);
  EXPECT_NEAR(d.vy, 0.01, 1e-12);
  EXPECT_NEAR(d.wz, 0.0, 1e-12);
}

TEST(SwerveKinematics, RejectsDegenerateConfigurations)
{
  EXPECT_THROW(SwerveKinematics({{0, 0}}, KinematicsLimits{}), std::invalid_argument);
  EXPECT_THROW(SwerveKinematics({{0, 0}, {0, 0}}, KinematicsLimits{}), std::invalid_argument);
  KinematicsLimits narrow;
  narrow.steering_min = -1.0;
  narrow.steering_max = 1.0;
  EXPECT_THROW(SwerveKinematics({{1, 0}, {-1, 0}}, narrow), std::invalid_argument);
}

TEST(SwerveKinematics, ModuleOnRotationCentreHoldsAngle)
{
  KinematicsLimits lim;
  SwerveKinematics k({{0.0, 0.0}, {1.0, 0.0}}, lim);
  const auto c = k.inverse({0.0, 0.0, 1.0}, {0.4, 0.0});
  EXPECT_DOUBLE_EQ(c[0].steering_angle, 0.4);
  EXPECT_DOUBLE_EQ(c[0].wheel_speed, 0.0);
  EXPECT_NEAR(std::abs(c[1].wheel_speed), 1.0, 1e-12);
}

TEST(SwerveKinematics, CosineScaleIsProjectionOntoMeasuredSteering)
{
  EXPECT_DOUBLE_EQ(SwerveKinematics::cosine_scale(1.0, 1.0), 1.0);
  EXPECT_NEAR(SwerveKinematics::cosine_scale(kPi / 3, 0.0), 0.5, 1e-12);
  // 반 바퀴 되감기 시작(측정이 목표와 반대): 바퀴를 거꾸로 굴리면 같은 방향 성분이 그대로 나온다
  EXPECT_NEAR(SwerveKinematics::cosine_scale(kPi, 0.0), -1.0, 1e-12);
}

TEST(SwerveKinematics, SlowModuleHoldsSteeringAndOnlyReversesWheel)
{
  KinematicsLimits lim;
  lim.steering_hold_speed = 0.05;
  SwerveKinematics k({{kHx, kHy}, {kHx, -kHy}, {-kHx, kHy}, {-kHx, -kHy}}, lim);
  // ω = 1 rad/s, 회전 중심이 앞왼쪽 바퀴 2 cm 오른쪽: 그 바퀴 속도는 (−0.02, 0) m/s (방향 180°)
  const Twist2D tw{kHy - 0.02, -kHx, 1.0};
  const double prev = 30.0 * kPi / 180.0;
  const auto c = k.inverse(tw, {prev, 0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(c[0].steering_angle, prev);  // 180°로 돌지 않는다
  EXPECT_NEAR(c[0].wheel_speed, -0.02 * std::cos(prev), 1e-12);  // 지금 방향으로 투영 → 역회전
  // 옆 방향 오차 = 원하는 속도 − 낸 속도 ≤ 그 바퀴 속도 < steering_hold_speed
  const double ex = -0.02 - c[0].wheel_speed * std::cos(prev), ey = -c[0].wheel_speed * std::sin(prev);
  EXPECT_LT(std::hypot(ex, ey), lim.steering_hold_speed);
  // 빠른 바퀴는 평소대로 정확한 방향
  const auto vel = k.module_velocities(tw);
  for (std::size_t i = 1; i < 4; ++i) {
    const double dir = c[i].steering_angle + (c[i].wheel_speed < 0 ? kPi : 0.0);
    EXPECT_NEAR(std::abs(c[i].wheel_speed), std::hypot(vel[i].first, vel[i].second), 1e-12);
    EXPECT_NEAR(std::cos(dir), vel[i].first / std::abs(c[i].wheel_speed), 1e-9);
    EXPECT_NEAR(std::sin(dir), vel[i].second / std::abs(c[i].wheel_speed), 1e-9);
  }
}

namespace
{
// 지면 기준 '회전하면서 직진' (v, ω)을 2바퀴 돌리며 조향 출력(360°/s 슬루)을 기록한다.
// 차체 기준 병진 방향이 −ω로 돌아 회전 중심이 반지름 v/ω 원을 그리며 각 바퀴 옆을 스쳐 지난다.
std::vector<std::vector<double>> spin_while_driving(double hold_speed, double v, double w)
{
  KinematicsLimits lim;
  lim.steering_min = -3.14159265;
  lim.steering_max = 3.14159265;
  lim.steering_hold_speed = hold_speed;
  SwerveKinematics k({{kHx, kHy}, {kHx, -kHy}, {-kHx, kHy}, {-kHx, -kHy}}, lim);
  const double dt = 0.01, step = 2.0 * kPi * dt;
  std::vector<double> target(4, 0.0), out;
  std::vector<std::vector<double>> hist;
  const int n = static_cast<int>(2.0 * 2.0 * kPi / w / dt);
  for (int s = 0; s < n; ++s) {
    const double a = w * s * dt;
    target = angles(k.inverse({v * std::cos(a), -v * std::sin(a), w}, target));
    if (out.empty()) {
      out = target;
    }
    for (std::size_t i = 0; i < 4; ++i) {
      out[i] += std::clamp(target[i] - out[i], -step, step);
    }
    hist.push_back(out);
  }
  return hist;
}

// 0.6 s 안에 90° 넘게 돈 조향 (녹화 분석과 같은 기준). second: 그 사이 ±180° 끝(2° 이내)에 닿았는지 = 범위 끝 되감기
std::vector<bool> big_swings(const std::vector<std::vector<double>> & hist)
{
  const std::size_t win = 60;
  std::vector<bool> at_limit;
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t s = 0; s + win < hist.size();) {
      if (std::abs(hist[s + win][i] - hist[s][i]) > kPi / 2) {
        double m = 0.0;
        for (std::size_t j = s; j <= s + win; ++j) {
          m = std::max(m, std::abs(hist[j][i]));
        }
        at_limit.push_back(m >= kPi - 2.0 * kPi / 180.0);
        s += win;
      } else {
        ++s;
      }
    }
  }
  return at_limit;
}
}  // namespace

TEST(SwerveKinematics, RotationCentrePassingNextToWheelDoesNotSwingSteering)
{
  // v = 0.3 m/s, ω = 0.72 rad/s (조종 UI 녹화와 같은 값): v/ω = 0.417 m, 바퀴는 중심에서 0.384 m → 3 cm 옆을 지난다
  const auto count_needless = [](const std::vector<bool> & ev) {
      return std::count(ev.begin(), ev.end(), false);
    };
  const auto before = big_swings(spin_while_driving(0.0, 0.3, 0.72));
  const auto after = big_swings(spin_while_driving(0.05, 0.3, 0.72));
  EXPECT_GT(count_needless(before), 0);  // 유지가 없으면 회전 중심이 지날 때마다 조향이 반 바퀴 가까이 돈다
  EXPECT_EQ(count_needless(after), 0);   // 남는 큰 조향은 ±180° 끝 되감기뿐
  EXPECT_LT(after.size(), before.size());
}

TEST(SwerveKinematics, MisalignmentScaleBoundsSideScrub)
{
  const double deg = kPi / 180.0;
  using airo_swerve_control::ModuleCommand;
  const std::vector<ModuleCommand> cmd{{0.0, 0.4}, {0.0, 0.4}, {0.0, 0.4}, {0.0, 0.4}};
  // 모두 정렬: 그대로
  EXPECT_DOUBLE_EQ(SwerveKinematics::misalignment_scale(cmd, {0.0, 0.0, 0.0, 0.0}, 0.05), 1.0);
  // 한 바퀴가 90° 남음: 0.4 m/s로 옆으로 끌릴 것을 0.05로 → 전체 × 0.125
  EXPECT_NEAR(SwerveKinematics::misalignment_scale(cmd, {90 * deg, 0.0, 0.0, 0.0}, 0.05), 0.125, 1e-12);
  // 반 바퀴 되감기 직전(180° 남음)은 투영으로 그대로 굴러가므로 끌리지 않는다
  EXPECT_NEAR(SwerveKinematics::misalignment_scale(cmd, {kPi, 0.0, 0.0, 0.0}, 0.05), 1.0, 1e-9);
  // 느린 바퀴의 오차는 상한 안이면 무시, 꺼져 있으면 1, 측정이 없으면 건너뜀
  const std::vector<ModuleCommand> slow{{0.0, 0.04}, {0.0, 0.4}, {0.0, 0.4}, {0.0, 0.4}};
  EXPECT_DOUBLE_EQ(SwerveKinematics::misalignment_scale(slow, {90 * deg, 0.0, 0.0, 0.0}, 0.05), 1.0);
  EXPECT_DOUBLE_EQ(SwerveKinematics::misalignment_scale(cmd, {90 * deg, 0.0, 0.0, 0.0}, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(SwerveKinematics::misalignment_scale(cmd, {NAN, 0.0, 0.0, 0.0}, 0.05), 1.0);
}

TEST(TwistLimiter, ClampsSpeedKeepingDirection)
{
  TwistLimits lim;
  const auto t = limit_twist({3.0, 4.0, 5.0}, {3.0, 4.0, 5.0}, 10.0, lim);
  EXPECT_NEAR(std::hypot(t.vx, t.vy), lim.max_linear_velocity, 1e-12);
  EXPECT_NEAR(t.vy / t.vx, 4.0 / 3.0, 1e-12);
  EXPECT_NEAR(t.wz, lim.max_angular_velocity, 1e-12);
}

TEST(TwistLimiter, LimitsAcceleration)
{
  TwistLimits lim;
  const auto t = limit_twist({0.0, 0.5, 1.0}, {}, 0.01, lim);
  EXPECT_NEAR(t.vy, lim.max_linear_acceleration * 0.01, 1e-12);
  EXPECT_NEAR(t.vx, 0.0, 1e-12);
  EXPECT_NEAR(t.wz, lim.max_angular_acceleration * 0.01, 1e-12);
}

namespace
{
KinematicsLimits wide_limits(bool unwind)
{
  KinematicsLimits lim;
  lim.steering_min = -6.28318531;
  lim.steering_max = 6.28318531;
  lim.steering_hold_speed = 0.05;
  lim.unwind_speed = unwind ? 0.10 : 0.0;
  lim.unwind_to_center = unwind;
  return lim;
}

// 지면 기준 직진하면서 회전 (v, ω)을 duration초 돌리며 바퀴가 빠를 때(0.1 m/s 이상) 생긴 '큰 조향 점프'
// (한 주기에 120° 넘게 바뀐 목표) 횟수. 느릴 때 미리 되감는 것은 끌림이 작아 세지 않는다
int big_target_jumps(const KinematicsLimits & lim, double v, double w, double duration)
{
  SwerveKinematics k({{kHx, kHy}, {kHx, -kHy}, {-kHx, kHy}, {-kHx, -kHy}}, lim);
  const double dt = 0.01;
  std::vector<double> target(4, 0.0);
  int jumps = 0;
  for (int s = 0; s < static_cast<int>(duration / dt); ++s) {
    const double a = w * s * dt;
    const Twist2D tw{v * std::cos(a), -v * std::sin(a), w};
    const auto next = angles(k.inverse(tw, target));
    const auto vel = k.module_velocities(tw);
    for (std::size_t i = 0; i < 4; ++i) {
      const double speed = std::hypot(vel[i].first, vel[i].second);
      if (speed >= 0.10 && std::abs(next[i] - target[i]) > 2.0 * kPi / 3.0) {
        ++jumps;
      }
      EXPECT_LE(std::abs(next[i]), lim.steering_max + 1e-9);
    }
    target = next;
  }
  return jumps;
}
}  // namespace

TEST(SwerveKinematics, ForcedUnwindAtWideLimitReturnsToCentre)
{
  const auto lim = wide_limits(true);
  const double prev = 2.0 * kPi - 0.01;  // +360° 끝
  const double target = prev + 0.1;       // 범위 밖으로 더 감아야 하는 방향
  const auto nearest = SwerveKinematics::optimize_angle(target, prev, lim.steering_min, lim.steering_max);
  EXPECT_NEAR(nearest.first, prev + 0.1 - kPi, 1e-9);  // 지금까지: 180° 되감고 바퀴 역회전
  const auto c = SwerveKinematics::choose_angle(target, prev, lim, false);
  EXPECT_NEAR(c.first, 0.09, 1e-9);  // 가운데까지 한 번에 (다음 되감기까지 여유 360°)
  EXPECT_FALSE(c.second);
}

TEST(SwerveKinematics, SlowModuleUnwindsTowardCentreAhead)
{
  const auto lim = wide_limits(true);
  const double prev = 1.1 * kPi;  // 198° 감겨 있음, 목표 방향은 그대로
  const auto slow = SwerveKinematics::choose_angle(prev, prev, lim, true);
  EXPECT_NEAR(slow.first, 0.1 * kPi, 1e-9);  // 느릴 때: 바퀴를 뒤집고 180° 되감아 둔다
  EXPECT_TRUE(slow.second);
  const auto fast = SwerveKinematics::choose_angle(prev, prev, lim, false);
  EXPECT_NEAR(fast.first, prev, 1e-9);  // 빠를 때는 건드리지 않는다
  EXPECT_FALSE(fast.second);
}

TEST(SwerveKinematics, HalfTurnRangeKeepsNearestChoice)
{
  KinematicsLimits lim;  // ±180°: 고를 여지가 없어 지금까지와 같다
  lim.unwind_speed = 0.1;
  lim.unwind_to_center = true;
  for (double prev : {-3.0, -1.0, 0.0, 2.0, 3.1}) {
    for (double t : {-2.5, 0.3, 1.7, 3.0}) {
      for (bool slow : {false, true}) {
        const auto a = SwerveKinematics::choose_angle(t, prev, lim, slow);
        const auto b = SwerveKinematics::optimize_angle(t, prev, lim.steering_min, lim.steering_max);
        EXPECT_EQ(a.first, b.first);
        EXPECT_EQ(a.second, b.second);
      }
    }
  }
}

TEST(SwerveKinematics, WideRangeWithUnwindRulesHalvesBigSteeringSwings)
{
  KinematicsLimits half;
  half.steering_hold_speed = 0.05;
  for (const auto [v, w] : {std::pair{0.1, 0.3}, std::pair{0.2, 0.3}, std::pair{0.4, 0.8}}) {
    const int before = big_target_jumps(half, v, w, 120.0);
    const int wide = big_target_jumps(wide_limits(false), v, w, 120.0);
    const int after = big_target_jumps(wide_limits(true), v, w, 120.0);
    EXPECT_GT(before, 0) << v << ' ' << w;
    EXPECT_LE(wide, before);
    EXPECT_LE(after * 2, before) << v << ' ' << w << ": " << before << " → " << after;
  }
}
