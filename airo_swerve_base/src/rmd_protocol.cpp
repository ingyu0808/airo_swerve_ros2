#include "airo_swerve_base/rmd_protocol.hpp"

#include <cstring>

namespace airo_swerve_base::rmd
{
namespace
{
CanFrame frame(uint8_t id, uint8_t cmd)
{
  CanFrame f;
  f.id = kCommandBase + id;
  f.len = 8;
  f.data.fill(0);
  f.data[0] = cmd;
  return f;
}

void put_u16(CanFrame & f, int at, uint16_t v)
{
  f.data[at] = static_cast<uint8_t>(v & 0xFF);
  f.data[at + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

void put_u32(CanFrame & f, int at, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    f.data[at + i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
  }
}

uint16_t get_u16(const CanFrame & f, int at)
{
  return static_cast<uint16_t>(f.data[at] | (f.data[at + 1] << 8));
}

uint32_t get_u32(const CanFrame & f, int at)
{
  return static_cast<uint32_t>(f.data[at]) | (static_cast<uint32_t>(f.data[at + 1]) << 8) |
         (static_cast<uint32_t>(f.data[at + 2]) << 16) | (static_cast<uint32_t>(f.data[at + 3]) << 24);
}
}  // namespace

CanFrame absolute_position(uint8_t id, int32_t angle_centideg, uint16_t max_speed_dps)
{
  auto f = frame(id, kAbsolutePosition);
  put_u16(f, 2, max_speed_dps);
  put_u32(f, 4, static_cast<uint32_t>(angle_centideg));
  return f;
}

CanFrame speed_control(uint8_t id, int32_t speed_centidps, uint8_t max_torque_percent)
{
  auto f = frame(id, kSpeedControl);
  f.data[1] = max_torque_percent;
  put_u32(f, 4, static_cast<uint32_t>(speed_centidps));
  return f;
}

CanFrame simple(uint8_t id, Command cmd)
{
  return frame(id, cmd);
}

CanFrame comm_watchdog(uint8_t id, uint32_t timeout_ms)
{
  auto f = frame(id, kCommWatchdog);
  put_u32(f, 4, timeout_ms);
  return f;
}

CanFrame set_can_id(uint8_t id, uint8_t new_id)
{
  auto f = frame(id, kFunctionControl);
  f.data[1] = kFunctionSetCanId;
  put_u32(f, 4, new_id);
  return f;
}

std::optional<uint8_t> reply_motor_id(const CanFrame & f)
{
  if (f.id > kReplyBase && f.id <= kReplyBase + kMaxId && f.len == 8) {
    return static_cast<uint8_t>(f.id - kReplyBase);
  }
  return std::nullopt;
}

MotionReply parse_motion_reply(const CanFrame & f)
{
  MotionReply r;
  r.temperature = static_cast<int8_t>(f.data[1]);
  r.current_a = static_cast<int16_t>(get_u16(f, 2)) * 0.01;
  r.speed_dps = static_cast<int16_t>(get_u16(f, 4));
  r.angle_deg = static_cast<int16_t>(get_u16(f, 6));
  return r;
}

int32_t parse_multi_turn_angle(const CanFrame & f)
{
  return static_cast<int32_t>(get_u32(f, 4));
}

Status1 parse_status1(const CanFrame & f)
{
  Status1 s;
  s.motor_temperature = static_cast<int8_t>(f.data[1]);
  s.mos_temperature = static_cast<int8_t>(f.data[2]);
  s.brake = f.data[3];
  s.voltage = get_u16(f, 4) * 0.1;
  s.error = get_u16(f, 6);
  return s;
}

std::string error_string(uint16_t e)
{
  if (e == 0) {
    return "정상";
  }
  struct Bit { uint16_t mask; const char * text; };
  static const Bit bits[] = {
    {0x0002, "실속(stall)"}, {0x0004, "저전압"}, {0x0008, "과전압"}, {0x0010, "상 과전류"},
    {0x0040, "전력 초과"}, {0x0080, "보정 파라미터 쓰기 오류"}, {0x0100, "과속"},
    {0x0800, "기판 과열"}, {0x1000, "모터 과열"}, {0x2000, "엔코더 보정 오류"}, {0x4000, "엔코더 데이터 오류"},
  };
  std::string out;
  for (const auto & b : bits) {
    if (e & b.mask) {
      out += (out.empty() ? "" : ", ") + std::string(b.text);
    }
  }
  if (out.empty()) {
    out = "알 수 없는 오류 비트";
  }
  return out;
}

bool is_latched_error(uint16_t e)
{
  return (e & (0x0002 | 0x0010 | 0x2000 | 0x4000)) != 0;
}

}  // namespace airo_swerve_base::rmd
