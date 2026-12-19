#include "airo_swerve_control/swerve_kinematics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace airo_swerve_control
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kZeroTwist = 1e-6;
constexpr double kZeroModuleSpeed = 1e-6;

double normalize(double a)
{
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}
}  // namespace

SwerveKinematics::SwerveKinematics(std::vector<ModulePosition> modules, KinematicsLimits limits)
: modules_(std::move(modules)), limits_(limits)
{
  if (modules_.size() < 2) {
    throw std::invalid_argument("swerve 기구학에는 모듈이 2개 이상 필요하다");
  }
  if (limits_.steering_max - limits_.steering_min < kPi - 1e-9) {
    throw std::invalid_argument("조향 범위가 π보다 좁으면 모든 방향을 낼 수 없다");
  }
  // AᵀA (3×3) — 행 2i: [1, 0, −y_i], 행 2i+1: [0, 1, x_i]
  const double n = static_cast<double>(modules_.size());
  double sx = 0.0, sy = 0.0, sr = 0.0;
  for (const auto & m : modules_) {
    sx += m.x;
    sy += m.y;
    sr += m.x * m.x + m.y * m.y;
  }
  const std::array<std::array<double, 3>, 3> ata{{{n, 0.0, -sy}, {0.0, n, sx}, {-sy, sx, sr}}};
  const double det =
    ata[0][0] * (ata[1][1] * ata[2][2] - ata[1][2] * ata[2][1]) -
    ata[0][1] * (ata[1][0] * ata[2][2] - ata[1][2] * ata[2][0]) +
    ata[0][2] * (ata[1][0] * ata[2][1] - ata[1][1] * ata[2][0]);
  if (std::abs(det) < 1e-12) {
    throw std::invalid_argument("모듈 배치가 퇴화되어 회전을 구할 수 없다 (모든 모듈이 한 점)");
  }
  std::array<std::array<double, 3>, 3> inv{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const int r1 = (c + 1) % 3, r2 = (c + 2) % 3, c1 = (r + 1) % 3, c2 = (r + 2) % 3;
      inv[r][c] = (ata[r1][c1] * ata[r2][c2] - ata[r1][c2] * ata[r2][c1]) / det;
    }
  }
  const std::size_t cols = 2 * modules_.size();
  pinv_.assign(3 * cols, 0.0);
  for (std::size_t i = 0; i < modules_.size(); ++i) {
    // Aᵀ의 열 2i = [1, 0, −y_i], 열 2i+1 = [0, 1, x_i]
    const std::array<double, 3> a0{1.0, 0.0, -modules_[i].y};
    const std::array<double, 3> a1{0.0, 1.0, modules_[i].x};
    for (int r = 0; r < 3; ++r) {
      double v0 = 0.0, v1 = 0.0;
      for (int k = 0; k < 3; ++k) {
        v0 += inv[r][k] * a0[k];
        v1 += inv[r][k] * a1[k];
      }
      pinv_[r * cols + 2 * i] = v0;
      pinv_[r * cols + 2 * i + 1] = v1;
    }
  }
}

std::vector<std::pair<double, double>> SwerveKinematics::module_velocities(const Twist2D & t) const
{
  std::vector<std::pair<double, double>> out;
  out.reserve(modules_.size());
  for (const auto & m : modules_) {
    out.emplace_back(t.vx - t.wz * m.y, t.vy + t.wz * m.x);
  }
  return out;
}

std::pair<double, bool> SwerveKinematics::optimize_angle(
  double target, double previous, double min, double max)
{
  target = normalize(target);
  double best = std::numeric_limits<double>::quiet_NaN();
  bool best_flip = false;
  double best_dist = std::numeric_limits<double>::infinity();
  for (int k = -4; k <= 4; ++k) {
    const double c = target + k * kPi;
    // 한계를 설정 파일의 유한 자릿수(예: 3.14159265 < π)로 적어도 정확히 ±180°인 목표를 받도록 1e-6 rad 여유를 두고
    // 아래에서 한계로 자른다. 여유가 없으면 180° 목표가 범위 밖이 되어 반대쪽(0°)으로 반 바퀴 돌아 버린다
    if (c < min - kLimitTolerance || c > max + kLimitTolerance) {
      continue;
    }
    const bool flip = (k % 2) != 0;
    // 역회전 후보에는 작은 가중(kFlipBias)을 더한다: 거리가 거의 같을 때(예: 0°에서 ±90°) 측정 잡음 때문에
    // 모듈마다 제각각 역회전을 고르지 않고 정방향을 고른다. 대가는 조향 이동이 최대 kFlipBias 더 길어지는 것뿐
    const double d = std::abs(c - previous) + (flip ? kFlipBias : 0.0);
    if (d < best_dist - 1e-9 || (std::abs(d - best_dist) <= 1e-9 && best_flip && !flip)) {
      best_dist = d;
      best = std::clamp(c, min, max);
      best_flip = flip;
    }
  }
  if (std::isnan(best)) {  // 생성자에서 범위 ≥ π를 확인하므로 오지 않는다
    return {std::clamp(target, min, max), false};
  }
  return {best, best_flip};
}

std::pair<double, bool> SwerveKinematics::choose_angle(
  double target, double previous, const KinematicsLimits & lim, bool slow)
{
  const auto best = optimize_angle(target, previous, lim.steering_min, lim.steering_max);
  // 범위가 한 바퀴(±180°) 이하면 고를 여지가 없다: 지금까지와 같다
  if (lim.steering_max - lim.steering_min <= 2.0 * kPi + 1e-3 || !std::isfinite(previous)) {
    return best;
  }
  // 범위 제한이 없을 때의 선택과 다르면 '한계 때문에 되감는' 경우
  const auto free = optimize_angle(target, previous, previous - 2.0 * kPi, previous + 2.0 * kPi);
  const bool forced = std::abs(best.first - free.first) > 1e-6;
  double max_travel = 0.0;
  if (forced && lim.unwind_to_center) {
    max_travel = 2.0 * kPi;
  } else if (!forced && slow && std::abs(previous) > 0.75 * kPi) {
    max_travel = 1.5 * kPi;
  } else {
    return best;
  }
  const double t = normalize(target);
  std::pair<double, bool> pick = best;
  double pick_abs = std::abs(best.first), pick_travel = std::abs(best.first - previous);
  for (int k = -6; k <= 6; ++k) {
    const double c = t + k * kPi;
    if (c < lim.steering_min - kLimitTolerance || c > lim.steering_max + kLimitTolerance) {
      continue;
    }
    const double travel = std::abs(c - previous);
    if (travel > max_travel + 1e-9) {
      continue;
    }
    const double a = std::abs(c);
    if (a < pick_abs - 1e-9 || (std::abs(a - pick_abs) <= 1e-9 && travel < pick_travel)) {
      pick = {std::clamp(c, lim.steering_min, lim.steering_max), (k % 2) != 0};
      pick_abs = a;
      pick_travel = travel;
    }
  }
  return pick;
}

double SwerveKinematics::cosine_scale(double target, double measured)
{
  return std::cos(target - measured);
}

double SwerveKinematics::misalignment_scale(
  const std::vector<ModuleCommand> & commands, const std::vector<double> & measured,
  double max_scrub_speed)
{
  if (max_scrub_speed <= 0.0) {
    return 1.0;
  }
  double worst = 0.0;
  for (std::size_t i = 0; i < commands.size() && i < measured.size(); ++i) {
    if (!std::isfinite(measured[i])) {
      continue;
    }
    worst = std::max(
      worst, std::abs(commands[i].wheel_speed) * std::abs(std::sin(commands[i].steering_angle - measured[i])));
  }
  return worst > max_scrub_speed ? max_scrub_speed / worst : 1.0;
}

std::vector<ModuleCommand> SwerveKinematics::inverse(
  const Twist2D & twist, const std::vector<double> & previous_steering) const
{
  if (previous_steering.size() != modules_.size()) {
    throw std::invalid_argument("previous_steering 크기가 모듈 수와 다르다");
  }
  std::vector<ModuleCommand> out(modules_.size());
  const bool stop = std::abs(twist.vx) < kZeroTwist && std::abs(twist.vy) < kZeroTwist &&
    std::abs(twist.wz) < kZeroTwist;
  const auto vel = module_velocities(twist);
  double max_speed = 0.0;
  for (std::size_t i = 0; i < modules_.size(); ++i) {
    const double speed = std::hypot(vel[i].first, vel[i].second);
    if (stop || speed < kZeroModuleSpeed) {
      out[i] = {previous_steering[i], 0.0};  // 정지: 조향각 유지
      continue;
    }
    if (speed < limits_.steering_hold_speed) {
      // 느린 모듈(회전 중심이 근처): 조향을 돌리지 않고 지금 방향으로 투영한 속도만 낸다. 회전 중심이 모듈 위를
      // 지나가면 투영의 부호가 바뀌어 바퀴만 역회전하고, 조향은 반 바퀴 돌지 않는다
      const double a = previous_steering[i];
      const double s = vel[i].first * std::cos(a) + vel[i].second * std::sin(a);
      out[i] = {a, s};
      max_speed = std::max(max_speed, std::abs(s));
      continue;
    }
    const auto [angle, flip] = choose_angle(
      std::atan2(vel[i].second, vel[i].first), previous_steering[i], limits_,
      limits_.unwind_speed > 0.0 && speed < limits_.unwind_speed);
    out[i] = {angle, flip ? -speed : speed};
    max_speed = std::max(max_speed, speed);
  }
  if (max_speed > limits_.max_wheel_speed && max_speed > 0.0) {
    const double k = limits_.max_wheel_speed / max_speed;
    for (auto & c : out) {
      c.wheel_speed *= k;
    }
  }
  return out;
}

Twist2D SwerveKinematics::solve(const std::vector<double> & b) const
{
  const std::size_t cols = 2 * modules_.size();
  double r[3] = {0.0, 0.0, 0.0};
  for (int row = 0; row < 3; ++row) {
    for (std::size_t c = 0; c < cols; ++c) {
      r[row] += pinv_[row * cols + c] * b[c];
    }
  }
  return {r[0], r[1], r[2]};
}

Twist2D SwerveKinematics::forward(
  const std::vector<double> & steering, const std::vector<double> & wheel_speed) const
{
  if (steering.size() != modules_.size() || wheel_speed.size() != modules_.size()) {
    throw std::invalid_argument("forward 입력 크기가 모듈 수와 다르다");
  }
  std::vector<double> b(2 * modules_.size());
  for (std::size_t i = 0; i < modules_.size(); ++i) {
    b[2 * i] = wheel_speed[i] * std::cos(steering[i]);
    b[2 * i + 1] = wheel_speed[i] * std::sin(steering[i]);
  }
  return solve(b);
}

Twist2D SwerveKinematics::forward_displacement(
  const std::vector<double> & steering_start, const std::vector<double> & steering_end,
  const std::vector<double> & wheel_travel) const
{
  if (steering_start.size() != modules_.size() || steering_end.size() != modules_.size() ||
    wheel_travel.size() != modules_.size())
  {
    throw std::invalid_argument("forward_displacement 입력 크기가 모듈 수와 다르다");
  }
  std::vector<double> mid(modules_.size());
  for (std::size_t i = 0; i < modules_.size(); ++i) {
    mid[i] = 0.5 * (steering_start[i] + steering_end[i]);  // 조향 범위 안에서 연속이라 감쌀 필요 없음
  }
  return forward(mid, wheel_travel);
}

Twist2D limit_twist(const Twist2D & target, const Twist2D & previous, double dt, const TwistLimits & lim)
{
  Twist2D t = target;
  const double v = std::hypot(t.vx, t.vy);
  if (v > lim.max_linear_velocity && v > 0.0) {
    t.vx *= lim.max_linear_velocity / v;
    t.vy *= lim.max_linear_velocity / v;
  }
  t.wz = std::clamp(t.wz, -lim.max_angular_velocity, lim.max_angular_velocity);
  if (dt <= 0.0) {
    return previous;
  }
  const double dvx = t.vx - previous.vx, dvy = t.vy - previous.vy;
  const double dv = std::hypot(dvx, dvy);
  const double max_dv = lim.max_linear_acceleration * dt;
  Twist2D out;
  if (dv > max_dv && dv > 0.0) {
    out.vx = previous.vx + dvx * max_dv / dv;
    out.vy = previous.vy + dvy * max_dv / dv;
  } else {
    out.vx = t.vx;
    out.vy = t.vy;
  }
  const double max_dw = lim.max_angular_acceleration * dt;
  out.wz = previous.wz + std::clamp(t.wz - previous.wz, -max_dw, max_dw);
  return out;
}

}  // namespace airo_swerve_control
