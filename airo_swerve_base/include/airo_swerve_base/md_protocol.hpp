// MDROBOT MDT 시리즈(MD400T) RS485 프로토콜 중 이 로봇이 쓰는 부분.
// 기준: 실물 MD400T 2대를 돌려 본 시험 프로그램(MD400T·RMD 실물 시험 프로그램)과
//       그 근거인 MD RS-485 통신사양서 V6.4h. 시험 프로그램에서 확인된 값:
//   - 19200 bps 8N1, 드라이버 ID 1(앞)·2(뒤), MOT1 = 왼쪽, MOT2 = 오른쪽
//   - 보내는 패킷 머리 183, 184 / 받는 패킷 머리 184, 183  (TMID 184 = PC 쪽 MID)
//   - PID 207(2채널 rpm, D6 = 0 응답 없음)을 보낸 뒤 PID 4로 PID 210(18바이트)을 따로 요청
//   - 패킷 사이 간격: 전송 시간 + 4 ms. 쓰기에는 PID 7(ACK)이 올 수 있다
//
// 패킷: RMID | TMID | ID | PID | LEN | DATA[LEN] | CHK
//   CHK = (−(앞의 모든 바이트 합)) & 0xFF  → 패킷 전체 합이 256의 배수. 다바이트 값은 리틀 엔디언
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace airo_swerve_base::md
{

constexpr uint8_t kMidDriver = 183;   // 0xB7 드라이버
constexpr uint8_t kMidPcMmi = 184;    // 0xB8 PC(MMI). 시험 프로그램이 쓰는 값 (기본)
constexpr uint8_t kMidPc = 172;       // 0xAC 공식 ROS1 노드가 쓰는 값 (실물 미확인)

enum Pid : uint8_t
{
  kReqPidData = 4,        // 데이터 요청: DATA[0] = 원하는 PID
  kAck = 7,               // 쓰기 확인 응답: DATA[0] = 쓴 PID
  kCommand = 10,          // 1바이트 명령 (kCmd*)
  kPosiReset = 13,        // 위치 0으로
  kUseEncPosi = 46,       // USE_ENC_POSI: 1이면 PID 210 위치가 엔코더 카운트 (0이면 홀 센서, MDROBOT 안내)
  kComWatchDelay = 185,   // 통신 감시 시간 (2바이트, 0.1 s 단위. 시험 프로그램 허용 범위 3~10)
  kModel = 205,           // 모델명 (ASCII, "MD400T")
  kPntVelCmd = 207,       // 2채널 속도 명령 (7바이트)
  kPntMainData = 210,     // 2채널 피드백 (18바이트)
};

enum CommandCode : uint8_t
{
  kCmdAlarmReset = 8,
};

struct Packet
{
  uint8_t rmid{0};
  uint8_t tmid{0};
  uint8_t id{0};
  uint8_t pid{0};
  std::vector<uint8_t> data;
};

struct ChannelFeedback
{
  int16_t rpm{0};
  int16_t current{0};    // 0.1 A
  uint8_t state{0};      // 비트: 0 알람, 1 속도 제어 실패, 2 과/저전압, 3 과온도, 4 과부하, 5 홀·엔코더, 6 방향 불일치, 7 스톨
  int32_t position{0};   // 엔코더 카운트
};

struct PntMainData
{
  ChannelFeedback ch[2];
};

uint8_t checksum(const uint8_t * bytes, std::size_t n);
std::vector<uint8_t> build_packet(uint8_t rmid, uint8_t tmid, uint8_t id, uint8_t pid, const std::vector<uint8_t> & data);

/// PID 207: 두 채널 rpm을 한 번에 (두 채널 모두 활성). reply=true면 D6 = 2 (PID 210 응답 요청, 실물 미확인)
std::vector<uint8_t> pnt_velocity_command(uint8_t pc_mid, uint8_t id, int16_t rpm1, int16_t rpm2, bool reply);
std::vector<uint8_t> request_pid(uint8_t pc_mid, uint8_t id, uint8_t pid);
std::vector<uint8_t> command(uint8_t pc_mid, uint8_t id, CommandCode cmd);
/// PID 185 쓰기 (2바이트)
std::vector<uint8_t> set_comm_watch(uint8_t pc_mid, uint8_t id, uint16_t ticks);

std::optional<PntMainData> parse_pnt_main_data(const Packet & p);
std::string state_string(uint8_t state);

/// 시작할 때 읽어 확인하는 설정 (시험 프로그램 controller.py의 EXPECTED·PID 71·PID 185와 같은 기준)
struct ExpectedParam
{
  uint8_t pid;
  uint8_t size;      // 응답 데이터 바이트 수
  int min;
  int max;           // min ≤ 값 ≤ max 이면 정상
  const char * meaning;
};
const std::vector<ExpectedParam> & startup_params();
/// 모델명(PID 205 응답) 확인: "MD400T" 또는 "MD400T-..."
bool is_md400t(const std::vector<uint8_t> & model_reply, std::string * name);
/// 읽은 값 → 문제 설명 (정상이면 빈 문자열)
std::string check_startup_params(uint8_t id, const std::map<uint8_t, int> & values);
/// 1~2바이트 리틀 엔디언 값
int little_endian(const std::vector<uint8_t> & data);

/// 바이트 스트림에서 체크섬이 맞는 패킷을 꺼낸다. 깨진 바이트는 하나씩 버리며 다시 맞춘다.
class Parser
{
public:
  void feed(const uint8_t * bytes, std::size_t n);
  std::optional<Packet> next();
  void clear() { buf_.clear(); }

private:
  std::deque<uint8_t> buf_;
};

}  // namespace airo_swerve_base::md
