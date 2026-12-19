// 프로토콜 바이트 단위 테스트. 기대값은 공식 문서·공식 코드에 나온 예제 패킷이다.
#include <gtest/gtest.h>

#include <map>
#include <string>
#include <vector>

#include "airo_swerve_base/md_protocol.hpp"
#include "airo_swerve_base/rmd_protocol.hpp"

using airo_swerve_base::CanFrame;
namespace md = airo_swerve_base::md;
namespace rmd = airo_swerve_base::rmd;

TEST(RmdProtocol, AbsolutePositionFrame)
{
  // 90.00° = 9000 = 0x2328, 최대속도 360 °/s = 0x0168, 모터 3 → 0x143
  const auto f = rmd::absolute_position(3, 9000, 360);
  EXPECT_EQ(f.id, 0x143u);
  EXPECT_EQ(f.len, 8);
  const std::array<uint8_t, 8> expected{0xA4, 0x00, 0x68, 0x01, 0x28, 0x23, 0x00, 0x00};
  EXPECT_EQ(f.data, expected);
}

TEST(RmdProtocol, NegativeAngleIsTwosComplement)
{
  const auto f = rmd::absolute_position(1, -9000, 500);
  const std::array<uint8_t, 8> expected{0xA4, 0x00, 0xF4, 0x01, 0xD8, 0xDC, 0xFF, 0xFF};
  EXPECT_EQ(f.data, expected);
}

TEST(RmdProtocol, SimpleCommandsAndWatchdog)
{
  EXPECT_EQ(rmd::simple(1, rmd::kReadMultiTurnAngle).data[0], 0x92);
  EXPECT_EQ(rmd::simple(32, rmd::kMotorStop).id, 0x160u);
  const auto w = rmd::comm_watchdog(2, 300);  // 300 = 0x012C
  const std::array<uint8_t, 8> expected{0xB3, 0, 0, 0, 0x2C, 0x01, 0, 0};
  EXPECT_EQ(w.data, expected);
  const auto id = rmd::set_can_id(1, 4);
  const std::array<uint8_t, 8> expected_id{0x20, 0x05, 0, 0, 0x04, 0, 0, 0};
  EXPECT_EQ(id.data, expected_id);
}

TEST(RmdProtocol, ParsesReplies)
{
  CanFrame f;
  f.id = 0x242;
  f.data = {0x92, 0, 0, 0, 0xD8, 0xDC, 0xFF, 0xFF};  // −90.00°
  ASSERT_EQ(rmd::reply_motor_id(f), 2);
  EXPECT_EQ(rmd::parse_multi_turn_angle(f), -9000);

  f.data = {0xA4, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00};  // 50°C, 1.00 A, 500 °/s, 45°
  const auto m = rmd::parse_motion_reply(f);
  EXPECT_EQ(m.temperature, 50);
  EXPECT_DOUBLE_EQ(m.current_a, 1.0);
  EXPECT_EQ(m.speed_dps, 500);
  EXPECT_EQ(m.angle_deg, 45);

  f.data = {0x9A, 0x28, 0x2A, 0x00, 0xE0, 0x01, 0x04, 0x00};  // 48.0 V, 저전압
  const auto s = rmd::parse_status1(f);
  EXPECT_DOUBLE_EQ(s.voltage, 48.0);
  EXPECT_EQ(s.error, 0x0004);
  EXPECT_EQ(rmd::error_string(s.error), "저전압");
  EXPECT_FALSE(rmd::is_latched_error(s.error));
  EXPECT_TRUE(rmd::is_latched_error(0x0002));

  f.id = 0x141 + 0x100;  // 0x241: ID 1
  EXPECT_EQ(rmd::reply_motor_id(f), 1);
  f.id = 0x141;  // 명령 프레임은 응답이 아니다
  EXPECT_FALSE(rmd::reply_motor_id(f).has_value());
}

TEST(MdProtocol, VelocityCommandMatchesOfficialExample)
{
  // MDROBOT 공식 ROS1 노드 예: +100 / −100 rpm, 응답 요청(ret=2)
  const std::vector<uint8_t> expected{0xB7, 0xAC, 0x01, 0xCF, 0x07, 0x01, 0x64, 0x00, 0x01, 0x9C, 0xFF, 0x02, 0xC3};
  EXPECT_EQ(md::pnt_velocity_command(md::kMidPc, 1, 100, -100, true), expected);
}

TEST(MdProtocol, FramesMatchVerifiedTestProgram)
{
  // 실물 MD400T를 돌린 시험 프로그램(실물 시험 프로그램)의 기대 바이트
  EXPECT_EQ(md::request_pid(md::kMidPcMmi, 1, md::kModel),
    (std::vector<uint8_t>{183, 184, 1, 4, 1, 205, 190}));
  EXPECT_EQ(md::pnt_velocity_command(md::kMidPcMmi, 2, -200, 200, false),
    (std::vector<uint8_t>{183, 184, 2, 207, 7, 1, 56, 255, 1, 200, 0, 0, 184}));
  const auto zero = md::pnt_velocity_command(md::kMidPcMmi, 2, 0, 0, false);
  EXPECT_EQ(std::vector<uint8_t>(zero.begin() + 5, zero.end() - 1), (std::vector<uint8_t>{1, 0, 0, 1, 0, 0, 0}));
  EXPECT_EQ(md::set_comm_watch(md::kMidPcMmi, 1, 5), (std::vector<uint8_t>{183, 184, 1, 185, 2, 5, 0, 208}));
  EXPECT_EQ(md::command(md::kMidPc, 1, md::kCmdAlarmReset),
    (std::vector<uint8_t>{0xB7, 0xAC, 0x01, 0x0A, 0x01, 0x08, 0x89}));
}

TEST(MdProtocol, StartupChecksFollowTestProgram)
{
  std::map<uint8_t, int> ok{{79, 5}, {21, 15}, {65, 15}, {156, 4096}, {170, 4096}, {46, 1}, {82, 0}, {71, 1},
    {185, 5}};
  EXPECT_EQ(md::check_startup_params(1, ok), "");
  auto bad = ok;
  bad[185] = 0;      // 통신 감시 꺼짐
  bad[156] = 1024;
  const auto problem = md::check_startup_params(2, bad);
  EXPECT_NE(problem.find("MD400T#2"), std::string::npos);
  EXPECT_NE(problem.find("PID 156 = 1024"), std::string::npos);
  EXPECT_NE(problem.find("PID 185 = 0"), std::string::npos);
  EXPECT_NE(problem.find("md_setup watchdog"), std::string::npos);
  bad = ok;
  bad.erase(71);
  EXPECT_NE(md::check_startup_params(1, bad).find("PID 71 읽기 실패"), std::string::npos);
  bad = ok;
  bad[46] = 0;       // 위치를 홀 센서로 센다 (한 바퀴 90) → odom이 1/180
  const auto hall = md::check_startup_params(1, bad);
  EXPECT_NE(hall.find("PID 46 = 0"), std::string::npos);
  EXPECT_NE(hall.find("md_setup encoder"), std::string::npos);
  bad = ok;
  bad[71] = 2;
  EXPECT_NE(md::check_startup_params(1, bad).find("PID 71"), std::string::npos);

  std::string name;
  EXPECT_TRUE(md::is_md400t({'M', 'D', '4', '0', '0', 'T', 0, 0}, &name));
  EXPECT_EQ(name, "MD400T");
  EXPECT_TRUE(md::is_md400t({'M', 'D', '4', '0', '0', 'T', '-', 'A'}, nullptr));
  EXPECT_FALSE(md::is_md400t({'M', 'D', '2', '0', '0', 'T'}, &name));
  EXPECT_EQ(md::little_endian({0x00, 0x10}), 4096);
}

TEST(MdProtocol, ParserSkipsAckAndEchoBeforeReply)
{
  // 쓰기 ACK(PID 7)와 우리가 보낸 요청의 에코가 응답 앞에 섞여도 응답을 찾는다
  md::Parser p;
  const auto echo = md::request_pid(md::kMidPcMmi, 1, md::kComWatchDelay);
  const auto ack = md::build_packet(md::kMidPcMmi, md::kMidDriver, 1, md::kAck, {md::kComWatchDelay});
  const auto reply = md::build_packet(md::kMidPcMmi, md::kMidDriver, 1, md::kComWatchDelay, {5, 0});
  std::vector<uint8_t> stream;
  for (const auto * v : {&echo, &ack, &reply}) {
    stream.insert(stream.end(), v->begin(), v->end());
  }
  p.feed(stream.data(), stream.size());
  std::vector<md::Packet> got;
  while (auto x = p.next()) {
    got.push_back(*x);
  }
  ASSERT_EQ(got.size(), 3u);
  EXPECT_EQ(got[0].tmid, md::kMidPcMmi);
  EXPECT_EQ(got[1].pid, md::kAck);
  EXPECT_EQ(got[2].pid, md::kComWatchDelay);
  EXPECT_EQ(md::little_endian(got[2].data), 5);
}

std::vector<uint8_t> main_data_reply(uint8_t id, int16_t rpm1, int32_t pos1, uint8_t st1, int16_t rpm2, int32_t pos2)
{
  std::vector<uint8_t> d;
  auto put16 = [&](int16_t v) {d.push_back(v & 0xFF); d.push_back((static_cast<uint16_t>(v) >> 8) & 0xFF);};
  auto put32 = [&](int32_t v) {for (int i = 0; i < 4; ++i) {d.push_back((static_cast<uint32_t>(v) >> (8 * i)) & 0xFF);}};
  put16(rpm1); put16(12); d.push_back(st1); put32(pos1);
  put16(rpm2); put16(-7); d.push_back(0); put32(pos2);
  return md::build_packet(md::kMidPcMmi, md::kMidDriver, id, md::kPntMainData, d);
}

TEST(MdProtocol, ParserFindsPacketInNoiseAndSplitReads)
{
  md::Parser p;
  const auto pkt = main_data_reply(2, 28, 123456, 0, -28, -654321);
  std::vector<uint8_t> stream{0x00, 0xFF, 0x13};                     // 잡음
  const auto echo = md::pnt_velocity_command(md::kMidPcMmi, 2, 28, -28, false);  // 반이중 에코
  stream.insert(stream.end(), echo.begin(), echo.end());
  stream.insert(stream.end(), pkt.begin(), pkt.end());
  p.feed(stream.data(), 10);  // 쪼개서 들어와도
  EXPECT_FALSE(p.next().has_value());  // 아직 덜 왔다
  p.feed(stream.data() + 10, stream.size() - 10);
  std::vector<md::Packet> got;
  while (auto x = p.next()) {
    got.push_back(*x);
  }
  ASSERT_EQ(got.size(), 2u);
  EXPECT_EQ(got[0].pid, md::kPntVelCmd);   // 에코 (TMID = PC) → 하드웨어 플러그인이 버린다
  EXPECT_EQ(got[0].tmid, md::kMidPcMmi);
  EXPECT_EQ(got[1].tmid, md::kMidDriver);
  const auto fb = md::parse_pnt_main_data(got[1]);
  ASSERT_TRUE(fb.has_value());
  EXPECT_EQ(fb->ch[0].rpm, 28);
  EXPECT_EQ(fb->ch[0].position, 123456);
  EXPECT_EQ(fb->ch[0].current, 12);
  EXPECT_EQ(fb->ch[1].rpm, -28);
  EXPECT_EQ(fb->ch[1].position, -654321);
  EXPECT_EQ(fb->ch[1].current, -7);
}

TEST(MdProtocol, ParserRejectsCorruptedChecksum)
{
  md::Parser p;
  auto pkt = main_data_reply(1, 5, 1, 0, 5, 1);
  pkt[8] ^= 0x40;  // 데이터 한 비트 깨짐
  p.feed(pkt.data(), pkt.size());
  EXPECT_FALSE(p.next().has_value());
}

TEST(MdProtocol, StateString)
{
  EXPECT_EQ(md::state_string(0), "정상");
  EXPECT_EQ(md::state_string(0x01 | 0x80), "알람, 스톨");
  EXPECT_EQ(md::state_string(32), "홀센서/엔코더 감지 실패");
}
