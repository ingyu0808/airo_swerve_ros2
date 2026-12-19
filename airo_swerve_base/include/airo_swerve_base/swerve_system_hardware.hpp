// 실물 swerve 로봇의 ros2_control 하드웨어 플러그인.
//
//   조향 4개: MyActuator RMD-X8-P20-150-E, CAN 1 Mbps (ZLG USBCAN 또는 SocketCAN 어댑터).
//             명령 0xA4(절대 다회전 위치 + 최대속도), 상태 0x92(다회전 각도 0.01°), 0x9A(전압·온도·오류),
//             통신 끊김 보호 0xB3 (응답이 보낸 값과 같아야 확인)
//   구동 4개: MDROBOT MDH250 인휠모터 ← MD400T 2채널 드라이버 2대, RS485 19200 bps.
//             명령 PID 207(2채널 rpm, 응답 없음) → PID 4로 PID 210(rpm·전류·상태·엔코더) 요청.
//             통신 방식·값은 실물에서 돌려 본 시험 프로그램(실물 시험 프로그램)과 같다.
//
// read()/write()는 막히지 않는다. CAN과 RS485는 각자 스레드가 정해진 주기로 주고받고, read()/write()는
// 뮤텍스로 최신 값만 주고받는다. RS485는 19200 bps라 한 주기(드라이버 2대 명령 + 피드백)에 약 60 ms가 걸려
// 바퀴 위치는 마지막 피드백 + 엔코더 속도 × 경과 시간으로 이어 붙여 100 Hz 컨트롤러에 매끄럽게 준다.
//
// 안전 상태:
//   WAITING  시작 직후. 모든 장치가 응답하고 시작 점검(MD400T 모델·설정, RMD 통신 끊김 보호)을 통과하면 ENABLED
//   ENABLED  명령을 모터로 보낸다
//   FAULT    장치 응답 끊김(comm_timeout_ms)·모터 알람·점검 실패. 바퀴 0 rpm, 조향은 새 목표를 보내지 않는다.
//            /swerve_hardware/reset (std_srvs/Trigger) 호출로만 ENABLED로 돌아간다 (auto_recover: true면 자동).
//   상태는 /diagnostics로 1 Hz 발행한다.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "airo_swerve_base/md_protocol.hpp"
#include "airo_swerve_base/rmd_protocol.hpp"
#include "airo_swerve_base/transports.hpp"

namespace airo_swerve_base
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SwerveSystemHardware : public hardware_interface::SystemInterface
{
public:
  ~SwerveSystemHardware() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;
  enum class Mode { kWaiting, kEnabled, kFault };

  struct Steering
  {
    std::string joint;
    uint8_t id{1};
    int dir{1};
    double zero_deg{0.0};
    double min_deg{-180.0};  // 조인트 범위 (URDF 명령 인터페이스 min/max)
    double max_deg{180.0};
    // ros2_control 쪽 (read/write 스레드만 접근)
    double cmd{std::numeric_limits<double>::quiet_NaN()};
    double pos{0.0};
    double vel{0.0};
    // 공유 (mutex_)
    double target_motor_deg{std::numeric_limits<double>::quiet_NaN()};
    bool angle_valid{false};
    int32_t angle_centideg{0};
    int16_t speed_dps{0};
    int8_t temperature{0};
    double current_a{0.0};
    double voltage{0.0};
    uint16_t error{0};
    bool seen{false};
    Clock::time_point last_seen{};
    bool reset_pending{false};
    // ENABLED로 들어갈 때 0x80을 한 번 보내고 이 주기 수만큼 0xA4를 쉰다. 실물 RMD는 전원 재투입 직후와 0x81 뒤에
    // 0xA4에 응답만 하고 움직이지 않다가 0x80을 받으면 풀린다 (2026-12 실물 확인)
    int release_cycles{0};
    bool watchdog_pending{false};
    bool watchdog_confirmed{false};  // 0xB3 응답이 보낸 값과 같았다
    int watchdog_attempts{0};
    std::string watchdog_problem;
  };

  struct Wheel
  {
    std::string joint;
    uint8_t md_id{1};
    int channel{1};
    int dir{1};
    double cmd{0.0};
    double pos{0.0};
    double vel{0.0};
    // 공유 (mutex_)
    int16_t target_rpm{0};
    bool fb_valid{false};
    int32_t raw_pos{0};
    int16_t rpm{0};
    int16_t current{0};
    uint8_t state{0};
    bool seen{false};
    Clock::time_point last_seen{};
    // 엔코더 속도 [카운트/s]: 연속한 두 피드백의 위치 차 / 시간 차
    bool prev_valid{false};
    int32_t prev_raw{0};
    int16_t prev_rpm{0};
    Clock::time_point prev_time{};
    bool enc_vel_valid{false};
    double enc_vel_cps{0.0};
    // 엔코더 1회전 카운트 추정 (rpm 피드백과 비교. 설정값 확인용)
    double cpr_estimate{0.0};
    int cpr_samples{0};
    bool cpr_warned{false};
    // 엔코더 연속성: 드라이버가 재부팅해 카운트가 0이 되어도 위치가 튀지 않게 다시 기준을 잡는다
    bool rebase{true};
    int32_t base_raw{0};
    double base_pos{0.0};
    double sample_pos{0.0};  // 마지막 피드백 위치 (이어 붙이기 전) [rad]
  };

  struct Driver
  {
    uint8_t id{1};
    bool alarm_reset_pending{false};
    // RS485 스레드 전용
    bool inspected{false};
    int misses{0};
    // 공유 (mutex_)
    bool checked{false};          // 시작 점검(모델명·설정 읽기)을 마쳤다
    std::string model;
    std::string config_problem;   // 비면 정상
  };

  void can_loop();
  void rs485_loop();
  // RS485 도우미 (rs485 스레드)
  bool md_send(const std::vector<uint8_t> & packet);
  std::optional<std::vector<uint8_t>> md_query(md::Parser & parser, uint8_t id, uint8_t pid);
  std::optional<std::vector<uint8_t>> md_wait(md::Parser & parser, uint8_t id, uint8_t pid, int timeout_ms);
  bool md_inspect(md::Parser & parser, Driver & d);
  void md_store_feedback(uint8_t id, const md::PntMainData & fb);
  void md_check_bus_idle();

  void supervise(Clock::time_point now);  // read()에서 호출, mutex_ 잡은 상태
  bool all_healthy_locked(Clock::time_point now, std::string * reason) const;
  void enter_fault_locked(const std::string & reason);
  void enable_locked();
  bool request_reset(std::string * message);
  void start_ros_node();
  void stop_ros_node();
  void publish_diagnostics();
  void stop_workers();

  // 설정
  std::string can_backend_{"zlg"};
  std::string can_interface_;
  ZlgCanConfig zlg_;
  std::string rs485_port_;
  int rs485_baudrate_{19200};
  uint8_t md_pc_mid_{md::kMidPcMmi};
  bool md_request_feedback_{true};
  bool md_check_params_{true};
  double can_rate_hz_{100.0};
  double rs485_rate_hz_{15.0};
  std::chrono::milliseconds comm_timeout_{400};
  uint32_t rmd_watchdog_ms_{300};
  uint16_t steering_max_speed_dps_{360};
  double wheel_counts_per_rev_{16384.0};
  int max_wheel_rpm_{200};
  bool auto_recover_{false};
  std::chrono::milliseconds startup_timeout_{3000};

  std::vector<Steering> steering_;
  std::vector<Wheel> wheels_;
  std::vector<Driver> drivers_;

  std::unique_ptr<CanBus> can_;
  SerialPort serial_;

  mutable std::mutex mutex_;
  Mode mode_{Mode::kWaiting};
  std::string fault_reason_;
  Clock::time_point activated_at_{};
  Clock::time_point healthy_since_{};
  bool healthy_streak_{false};
  uint64_t can_cycles_{0}, rs485_cycles_{0}, rs485_timeouts_{0};
  double rs485_cycle_hz_{0.0};       // 실제 RS485 주기 (지수 평균)
  double extrapolate_limit_s_{0.2};  // 바퀴 위치 이어 붙이기 최대 시간

  std::atomic<bool> running_{false};
  std::thread can_thread_;
  std::thread rs485_thread_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread executor_thread_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

}  // namespace airo_swerve_base
