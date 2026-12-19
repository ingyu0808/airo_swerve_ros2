#include "airo_swerve_base/md_protocol.hpp"

#include <algorithm>

namespace airo_swerve_base::md
{

uint8_t checksum(const uint8_t * bytes, std::size_t n)
{
  unsigned sum = 0;
  for (std::size_t i = 0; i < n; ++i) {
    sum += bytes[i];
  }
  return static_cast<uint8_t>((-static_cast<int>(sum)) & 0xFF);
}

std::vector<uint8_t> build_packet(
  uint8_t rmid, uint8_t tmid, uint8_t id, uint8_t pid, const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> p;
  p.reserve(6 + data.size());
  for (const uint8_t b : {rmid, tmid, id, pid, static_cast<uint8_t>(data.size())}) {
    p.push_back(b);
  }
  for (const uint8_t b : data) {
    p.push_back(b);
  }
  p.push_back(checksum(p.data(), p.size()));
  return p;
}

std::vector<uint8_t> pnt_velocity_command(uint8_t pc_mid, uint8_t id, int16_t rpm1, int16_t rpm2, bool reply)
{
  const auto u1 = static_cast<uint16_t>(rpm1), u2 = static_cast<uint16_t>(rpm2);
  return build_packet(kMidDriver, pc_mid, id, kPntVelCmd, {
    1, static_cast<uint8_t>(u1 & 0xFF), static_cast<uint8_t>(u1 >> 8),
    1, static_cast<uint8_t>(u2 & 0xFF), static_cast<uint8_t>(u2 >> 8),
    static_cast<uint8_t>(reply ? 2 : 0)});
}

std::vector<uint8_t> request_pid(uint8_t pc_mid, uint8_t id, uint8_t pid)
{
  return build_packet(kMidDriver, pc_mid, id, kReqPidData, {pid});
}

std::vector<uint8_t> command(uint8_t pc_mid, uint8_t id, CommandCode cmd)
{
  return build_packet(kMidDriver, pc_mid, id, kCommand, {static_cast<uint8_t>(cmd)});
}

std::vector<uint8_t> set_comm_watch(uint8_t pc_mid, uint8_t id, uint16_t ticks)
{
  return build_packet(kMidDriver, pc_mid, id, kComWatchDelay,
    {static_cast<uint8_t>(ticks & 0xFF), static_cast<uint8_t>(ticks >> 8)});
}

std::optional<PntMainData> parse_pnt_main_data(const Packet & p)
{
  if (p.pid != kPntMainData || p.data.size() < 18) {
    return std::nullopt;
  }
  PntMainData out;
  for (int c = 0; c < 2; ++c) {
    const uint8_t * d = p.data.data() + 9 * c;
    out.ch[c].rpm = static_cast<int16_t>(d[0] | (d[1] << 8));
    out.ch[c].current = static_cast<int16_t>(d[2] | (d[3] << 8));
    out.ch[c].state = d[4];
    out.ch[c].position = static_cast<int32_t>(
      static_cast<uint32_t>(d[5]) | (static_cast<uint32_t>(d[6]) << 8) |
      (static_cast<uint32_t>(d[7]) << 16) | (static_cast<uint32_t>(d[8]) << 24));
  }
  return out;
}

std::string state_string(uint8_t s)
{
  if (s == 0) {
    return "정상";
  }
  static const char * names[8] = {
    "알람", "속도 제어 실패", "과전압/저전압", "과온도", "과부하/FAULT", "홀센서/엔코더 감지 실패", "회전방향 불일치", "스톨"};
  std::string out;
  for (int b = 0; b < 8; ++b) {
    if (s & (1 << b)) {
      out += (out.empty() ? "" : ", ") + std::string(names[b]);
    }
  }
  return out;
}

const std::vector<ExpectedParam> & startup_params()
{
  static const std::vector<ExpectedParam> params{
    {79, 1, 5, 5, "시험 프로그램 기준값"},
    {21, 1, 15, 15, "MOT1 홀 타입 = 극수/2 (MDH250 30극)"},
    {65, 1, 15, 15, "MOT2 홀 타입 = 극수/2 (MDH250 30극)"},
    {156, 2, 4096, 4096, "MOT1 엔코더 PPR (MDH250 4096)"},
    {170, 2, 4096, 4096, "MOT2 엔코더 PPR (MDH250 4096)"},
    {kUseEncPosi, 1, 1, 1, "위치를 엔코더로 셈. 0이면 홀 센서(한 바퀴 90)라 odom이 1/180 → ros2 run airo_swerve_base md_setup encoder"},
    {82, 1, 0, 0, "시험 프로그램 기준값"},
    {71, 1, 0, 1, "시험 프로그램 기준값 (0 또는 1)"},
    {kComWatchDelay, 2, 3, 10, "통신 감시 0.3~1.0 s (끊기면 드라이버가 스스로 정지)"},
  };
  return params;
}

bool is_md400t(const std::vector<uint8_t> & model_reply, std::string * name)
{
  std::string n(model_reply.begin(), model_reply.end());
  while (!n.empty() && (n.back() == '\0' || n.back() == ' ')) {
    n.pop_back();
  }
  for (auto & c : n) {
    if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) > 0x7E) {
      c = '?';
    }
  }
  if (name) {
    *name = n;
  }
  return n == "MD400T" || n.rfind("MD400T-", 0) == 0;
}

int little_endian(const std::vector<uint8_t> & data)
{
  int v = 0;
  for (std::size_t i = 0; i < data.size() && i < 4; ++i) {
    v |= static_cast<int>(data[i]) << (8 * i);
  }
  return v;
}

std::string check_startup_params(uint8_t id, const std::map<uint8_t, int> & values)
{
  std::string out;
  for (const auto & p : startup_params()) {
    const auto it = values.find(p.pid);
    std::string problem;
    if (it == values.end()) {
      problem = "PID " + std::to_string(p.pid) + " 읽기 실패";
    } else if (it->second < p.min || it->second > p.max) {
      problem = "PID " + std::to_string(p.pid) + " = " + std::to_string(it->second) + " (기대 " +
        (p.min == p.max ? std::to_string(p.min) : std::to_string(p.min) + "~" + std::to_string(p.max)) +
        ", " + p.meaning + ")";
      if (p.pid == kComWatchDelay) {
        problem += " → ros2 run airo_swerve_base md_setup watchdog";
      }
    }
    if (!problem.empty()) {
      out += (out.empty() ? "MD400T#" + std::to_string(id) + " 설정: " : "; ") + problem;
    }
  }
  return out;
}

void Parser::feed(const uint8_t * bytes, std::size_t n)
{
  buf_.insert(buf_.end(), bytes, bytes + n);
  if (buf_.size() > 4096) {  // 쓰레기만 계속 쌓이는 경우
    buf_.erase(buf_.begin(), buf_.end() - 1024);
  }
}

std::optional<Packet> Parser::next()
{
  auto is_mid = [](uint8_t b) {return b == kMidPc || b == kMidDriver || b == kMidPcMmi;};
  while (buf_.size() >= 6) {
    // 헤더가 그럴듯하지 않으면 바로 버린다 (쓰레기 바이트의 큰 LEN 때문에 기다리지 않게)
    if (!is_mid(buf_[0]) || !is_mid(buf_[1]) || buf_[4] > 64) {
      buf_.pop_front();
      continue;
    }
    const std::size_t len = buf_[4];
    const std::size_t total = 5 + len + 1;
    if (buf_.size() < total) {
      return std::nullopt;
    }
    unsigned sum = 0;
    for (std::size_t i = 0; i < total; ++i) {
      sum += buf_[i];
    }
    if ((sum & 0xFF) == 0) {
      Packet p;
      p.rmid = buf_[0];
      p.tmid = buf_[1];
      p.id = buf_[2];
      p.pid = buf_[3];
      p.data.assign(buf_.begin() + 5, buf_.begin() + 5 + static_cast<long>(len));
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(total));
      return p;
    }
    buf_.pop_front();
  }
  return std::nullopt;
}

}  // namespace airo_swerve_base::md
