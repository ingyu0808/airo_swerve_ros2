// MyActuator RMD-X(V4.x) CAN 프로토콜 중 이 로봇이 쓰는 부분.
// 출처: MyActuator "RMD CAN BUS Motor Motion Protocol V4.4" (MyActuator 공식, 쪽수는 인쇄 번호)
//   - CAN 2.0A 표준 ID, DLC 8, 기본 1 Mbps. 명령 0x140+ID, 응답 0x240+ID (ID 1~32), p.1
//   - 다바이트 값은 리틀 엔디언. 각도·속도는 감속기 출력축 기준
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace airo_swerve_base
{

struct CanFrame
{
  uint32_t id{0};
  uint8_t len{8};
  std::array<uint8_t, 8> data{};
};

namespace rmd
{

constexpr uint32_t kCommandBase = 0x140;
constexpr uint32_t kReplyBase = 0x240;
constexpr uint8_t kMaxId = 32;

enum Command : uint8_t
{
  kSpeedControl = 0xA2,         // p.66
  kAbsolutePosition = 0xA4,     // p.73  D2-3 maxSpeed u16 [°/s], D4-7 angle i32 [0.01°]
  kReadMultiTurnAngle = 0x92,   // p.38  응답 D4-7 i32 [0.01°]
  kReadStatus1 = 0x9A,          // p.44  온도, 전압, 오류
  kReadStatus2 = 0x9C,          // p.51  R2 응답
  kMotorShutdown = 0x80,        // p.58  출력 끄고 상태 초기화
  kMotorStop = 0x81,            // p.59  폐루프 유지, 속도 0
  kSystemReset = 0x76,          // p.122 응답 없음
  kSetZeroCurrentPosition = 0x64,  // p.35  ROM에 씀 (재시작 후 적용)
  kCommWatchdog = 0xB3,         // p.130 D4-7 u32 [ms], 0 = 끔
  kFunctionControl = 0x20,      // p.142 D1 index, D4-7 value
};

constexpr uint8_t kFunctionSetCanId = 0x05;  // 0x20 index 0x05: CAN ID 변경 (ROM, 재시작 후 적용)

/// 응답 R2 (A1/A2/A4/A8, 9C): D1 온도 i8 [°C], D2-3 iq i16 [0.01 A], D4-5 속도 i16 [°/s], D6-7 각도 i16 [°]
struct MotionReply
{
  int8_t temperature{0};
  double current_a{0.0};
  int16_t speed_dps{0};
  int16_t angle_deg{0};
};

/// 0x9A: D1 모터 온도, D2 MOS 온도, D3 브레이크, D4-5 전압 u16 [0.1 V], D6-7 오류 비트
struct Status1
{
  int8_t motor_temperature{0};
  int8_t mos_temperature{0};
  uint8_t brake{0};
  double voltage{0.0};
  uint16_t error{0};
};

CanFrame absolute_position(uint8_t id, int32_t angle_centideg, uint16_t max_speed_dps);
CanFrame speed_control(uint8_t id, int32_t speed_centidps, uint8_t max_torque_percent = 0);
CanFrame simple(uint8_t id, Command cmd);  // 0x92, 0x9A, 0x9C, 0x80, 0x81, 0x76, 0x64
CanFrame comm_watchdog(uint8_t id, uint32_t timeout_ms);
CanFrame set_can_id(uint8_t id, uint8_t new_id);

/// 응답 프레임이면 모터 ID (1~32), 아니면 nullopt
std::optional<uint8_t> reply_motor_id(const CanFrame & frame);
MotionReply parse_motion_reply(const CanFrame & frame);
int32_t parse_multi_turn_angle(const CanFrame & frame);
Status1 parse_status1(const CanFrame & frame);
/// 오류 비트를 사람이 읽는 문자열로 (p.46-49)
std::string error_string(uint16_t error);
/// 재시작해야 풀리는 오류인지 (실속, 상 과전류, 엔코더 보정/데이터, p.168-170)
bool is_latched_error(uint16_t error);

}  // namespace rmd
}  // namespace airo_swerve_base
