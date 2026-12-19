// 4륜(일반적으로 N륜) swerve 기구학. ROS에 의존하지 않는다.
//
// 좌표: base_link 기준 x 앞, y 왼쪽, z 위. 모듈 i의 조향축 위치 (x_i, y_i).
// 조향각 θ_i = 0이면 바퀴가 +x로 굴러가고, 양의 바퀴 속도 = 조향 방향으로 전진.
//
// 역기구학: 차체 속도 (vx, vy, ωz)에서 모듈 i의 접지점 속도는
//     v_ix = vx − ωz·y_i,   v_iy = vy + ωz·x_i
// 이고, 조향각 θ_i = atan2(v_iy, v_ix), 바퀴 선속도 s_i = |v_i|.
// 같은 방향을 θ와 θ+π(바퀴 역회전) 두 가지로 낼 수 있으므로, 조향 범위 안에서 직전 조향각에
// 가장 가까운 쪽을 고른다 (각도 최적화). 어느 바퀴든 최대속도를 넘으면 모든 바퀴를 같은 비율로 줄여
// 운동 방향을 유지한다 (desaturation).
//
// 특이점: 회전 중심(ICR)이 모듈 근처를 지나면 그 모듈 속도가 0 근처를 지나고, 필요한 방향이 짧은 시간에
// ~180° 바뀐다. 방향을 따라 조향을 돌리면 '바퀴가 훅 도는' 동작이 되므로, 느린 모듈(steering_hold_speed 미만)은
// 조향각을 붙잡고 그 방향으로 투영한 속도만 낸다 (부호가 바뀌면 바퀴 역회전). 옆 방향 오차는 그 속도 이하.
//
// 되감기: 슬립링이 없어 조향 범위가 유한하다. 회전하면서 이동하면 바퀴 방향이 한쪽으로 계속 감겨 결국 한계에서
// 되감아야 한다. 범위가 ±180°보다 넓으면 (1) 모듈이 느릴 때(unwind_speed 미만) 미리 가운데(0°) 쪽 후보로 감아 두고
// (2) 한계 때문에 어쩔 수 없이 되감을 때는 가장 가운데에 가까운 후보로 한 번에 돌아온다 (되감기 횟수 절반).
//
// 순기구학: 위 식을 모듈마다 2개씩 쌓으면 2N×3 선형계 A·[vx vy ωz]ᵀ = b가 되고,
// 최소제곱해 [vx vy ωz]ᵀ = (AᵀA)⁻¹Aᵀ b로 푼다. 바퀴 미끄럼이나 조향 오차가 있으면 오차를 고르게 나눈다.
#pragma once

#include <cstddef>
#include <utility>
#include <vector>

namespace airo_swerve_control
{

struct Twist2D
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct ModulePosition
{
  double x{0.0};
  double y{0.0};
};

struct ModuleCommand
{
  double steering_angle{0.0};  // rad, 조향 범위 안
  double wheel_speed{0.0};     // m/s, 부호 있음 (조향 방향 기준)
};

struct KinematicsLimits
{
  double steering_min{-3.14159265358979323846};
  double steering_max{3.14159265358979323846};
  double max_wheel_speed{2.0};  // m/s, 바퀴 접지점 기준
  /// 이보다 느린 모듈은 조향각을 유지하고 그 방향 투영 속도만 낸다 [m/s]. 0이면 끔.
  double steering_hold_speed{0.0};
  /// 범위가 ±180°보다 넓을 때, 이보다 느린 모듈은 감긴 조향을 가운데 쪽으로 미리 되감는다 [m/s]. 0이면 끔.
  double unwind_speed{0.0};
  /// 한계 때문에 되감을 때 가장 가운데에 가까운 후보(최대 360° 이동)로 간다. false면 가장 가까운 후보(180°).
  bool unwind_to_center{false};
};

class SwerveKinematics
{
public:
  SwerveKinematics(std::vector<ModulePosition> modules, KinematicsLimits limits);

  std::size_t size() const { return modules_.size(); }
  const KinematicsLimits & limits() const { return limits_; }

  /// 차체 속도 → 모듈별 접지점 속도 벡터 (vx_i, vy_i).
  std::vector<std::pair<double, double>> module_velocities(const Twist2D & twist) const;

  /// 역기구학. previous_steering: 직전 조향 명령(처음엔 측정값). 정지 명령이면 조향각을 유지하고 속도 0,
  /// steering_hold_speed보다 느린 모듈은 조향각을 유지하고 그 방향 투영 속도(부호 있음).
  std::vector<ModuleCommand> inverse(
    const Twist2D & twist, const std::vector<double> & previous_steering) const;

  /// 순기구학 (속도): 조향각과 바퀴 선속도 [m/s]에서 차체 속도를 최소제곱으로.
  Twist2D forward(
    const std::vector<double> & steering, const std::vector<double> & wheel_speed) const;

  /// 순기구학 (변위): 한 주기 동안 바퀴가 굴러간 거리 [m]와 그 사이 조향각(시작·끝)에서 차체 변위 (dx, dy, dθ).
  Twist2D forward_displacement(
    const std::vector<double> & steering_start, const std::vector<double> & steering_end,
    const std::vector<double> & wheel_travel) const;

  /// 역회전 후보에 더하는 거리 가중 [rad]. 거의 같은 거리면 정방향을 고르게 한다.
  static constexpr double kFlipBias = 0.05;
  /// 조향 한계 비교 여유 [rad]. 이만큼 넘는 후보는 한계로 잘라 쓴다.
  static constexpr double kLimitTolerance = 1e-6;

  /// target과 같은 방향을 내는 조향각 중 [min, max] 안에서 previous에 가장 가까운 것
  /// (역회전 후보는 kFlipBias만큼 멀게 본다). second = 바퀴 역회전 여부.
  static std::pair<double, bool> optimize_angle(
    double target, double previous, double min, double max);

  /// 되감기 규칙까지 넣은 조향각 선택 (위 설명). slow = 모듈 속도 < unwind_speed.
  static std::pair<double, bool> choose_angle(
    double target, double previous, const KinematicsLimits & limits, bool slow);

  /// 조향이 목표에 덜 돌아갔을 때 바퀴 속도에 곱할 비율 cos(목표 − 측정) = 측정 방향으로의 투영.
  /// 90°보다 많이 남았으면 음수: 바퀴를 거꾸로 굴려야 같은 방향 성분이 나온다 (0으로 자르면 조향이 도는 동안
  /// 바퀴가 멈춘 채 끌린다).
  static double cosine_scale(double target, double measured);

  /// 조향이 덜 돈 모듈은 옆으로 |s_i|·|sin(목표 − 측정)| 속도로 끌린다. 가장 많이 끌리는 모듈이
  /// max_scrub_speed를 넘지 않도록 차체 속도 전체에 곱할 비율 (0, 1]. 모든 모듈을 같은 비율로 줄이면 회전 중심이
  /// 그대로라 다른 모듈은 조향을 다시 돌릴 필요가 없다 (동기 감속). max_scrub_speed ≤ 0이면 1.
  /// measured가 유한하지 않은 모듈은 건너뛴다.
  static double misalignment_scale(
    const std::vector<ModuleCommand> & commands, const std::vector<double> & measured,
    double max_scrub_speed);

private:
  Twist2D solve(const std::vector<double> & b) const;

  std::vector<ModulePosition> modules_;
  KinematicsLimits limits_;
  std::vector<double> pinv_;  // 3 × 2N, 행 우선
};

/// 명령 속도 제한: 병진 속도 벡터 크기·가속도, 회전 속도·각가속도.
struct TwistLimits
{
  double max_linear_velocity{0.8};
  double max_linear_acceleration{1.0};
  double max_angular_velocity{1.2};
  double max_angular_acceleration{2.0};
};

/// target을 제한값 안으로 자르고, previous에서 dt 동안 가속도 제한을 넘지 않게 옮긴다.
/// 병진은 벡터 크기로 제한해서 방향이 바뀌지 않는다.
Twist2D limit_twist(const Twist2D & target, const Twist2D & previous, double dt, const TwistLimits & limits);

}  // namespace airo_swerve_control
