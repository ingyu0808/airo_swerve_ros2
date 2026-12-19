#include "airo_swerve_base/swerve_system_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace airo_swerve_base
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kSteeringRangeMarginDeg = 10.0;  // 오버슈트 여유
constexpr int kReleaseCycles = 5;  // 0x80 뒤 0xA4를 쉬는 CAN 주기 수 (100 Hz면 50 ms)
constexpr int kWatchdogAttempts = 5;              // 0xB3 재시도 상한 (장치에 기록될 수 있어 반복하지 않는다)
constexpr int kMdMissesBeforeRecheck = 3;         // MD400T 응답이 연속으로 빠지면 다시 시작 점검
const rclcpp::Logger kLogger = rclcpp::get_logger("SwerveSystemHardware");

std::string param(const std::unordered_map<std::string, std::string> & m, const std::string & key,
  const std::string & fallback)
{
  const auto it = m.find(key);
  return it == m.end() ? fallback : it->second;
}

bool to_bool(const std::string & s)
{
  std::string l = s;
  std::transform(l.begin(), l.end(), l.begin(), ::tolower);
  return l == "true" || l == "1" || l == "yes";
}

int direction(const std::string & s)
{
  return std::stoi(s) < 0 ? -1 : 1;
}

/// 32비트 엔코더 카운트 차 (넘침 고려)
int32_t count_diff(int32_t a, int32_t b)
{
  return static_cast<int32_t>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b));
}

double seconds(std::chrono::steady_clock::duration d)
{
  return std::chrono::duration<double>(d).count();
}
}  // namespace

SwerveSystemHardware::~SwerveSystemHardware()
{
  stop_workers();
  stop_ros_node();
}

CallbackReturn SwerveSystemHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hp = info_.hardware_parameters;
  try {
    can_backend_ = param(hp, "can_backend", "zlg");
    can_interface_ = param(hp, "can_interface", "can0");
    zlg_.library = param(hp, "zlg_library", "libusbcan.so");
    zlg_.device_type = static_cast<uint32_t>(std::stoul(param(hp, "zlg_device_type", "3")));
    zlg_.device_index = static_cast<uint32_t>(std::stoul(param(hp, "zlg_device_index", "0")));
    zlg_.channel = static_cast<uint32_t>(std::stoul(param(hp, "zlg_channel", "0")));
    zlg_.bitrate = static_cast<uint32_t>(std::stoul(param(hp, "can_bitrate", "1000000")));
    rs485_port_ = param(hp, "rs485_port", "/dev/swerve_rs485");
    rs485_baudrate_ = std::stoi(param(hp, "rs485_baudrate", "19200"));
    md_pc_mid_ = static_cast<uint8_t>(std::stoi(param(hp, "md_pc_mid", "184")));
    const std::string feedback_mode = param(hp, "md_feedback_mode", "request");
    if (feedback_mode != "reply" && feedback_mode != "request") {
      throw std::invalid_argument("md_feedback_mode는 request 또는 reply: " + feedback_mode);
    }
    md_request_feedback_ = feedback_mode == "request";
    md_check_params_ = to_bool(param(hp, "md_check_params", "true"));
    can_rate_hz_ = std::stod(param(hp, "can_rate_hz", "100"));
    rs485_rate_hz_ = std::stod(param(hp, "rs485_rate_hz", "15"));
    comm_timeout_ = std::chrono::milliseconds(std::stoi(param(hp, "comm_timeout_ms", "400")));
    rmd_watchdog_ms_ = static_cast<uint32_t>(std::stoi(param(hp, "rmd_comm_watchdog_ms", "300")));
    steering_max_speed_dps_ = static_cast<uint16_t>(std::stoi(param(hp, "steering_max_speed_dps", "360")));
    wheel_counts_per_rev_ = std::stod(param(hp, "wheel_counts_per_rev", "16384"));
    max_wheel_rpm_ = std::stoi(param(hp, "max_wheel_rpm", "200"));
    auto_recover_ = to_bool(param(hp, "auto_recover", "false"));
    startup_timeout_ = std::chrono::milliseconds(std::stoi(param(hp, "startup_timeout_ms", "3000")));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(kLogger, "하드웨어 파라미터 오류: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (can_rate_hz_ <= 0.0 || rs485_rate_hz_ <= 0.0 || wheel_counts_per_rev_ <= 0.0) {
    RCLCPP_ERROR(kLogger, "can_rate_hz, rs485_rate_hz, wheel_counts_per_rev는 양수여야 한다");
    return CallbackReturn::ERROR;
  }
  if (max_wheel_rpm_ <= 0 || max_wheel_rpm_ > 200) {
    RCLCPP_ERROR(kLogger, "max_wheel_rpm은 1~200 (MD400T PID 207 범위, MDH250 정격 200 rpm)");
    return CallbackReturn::ERROR;
  }
  can_ = make_can_bus(can_backend_, can_interface_, zlg_);
  if (!can_) {
    RCLCPP_ERROR(kLogger, "can_backend는 zlg 또는 socketcan: '%s'", can_backend_.c_str());
    return CallbackReturn::ERROR;
  }
  // 피드백 간격(약 1/주기)의 2배까지만 위치를 이어 붙인다
  extrapolate_limit_s_ = std::clamp(2.0 / rs485_rate_hz_, 0.05, 0.25);

  std::set<uint8_t> rmd_ids;
  std::set<std::pair<uint8_t, int>> md_channels;
  std::set<uint8_t> md_ids;
  for (const auto & j : info_.joints) {
    if (j.command_interfaces.size() != 1) {
      RCLCPP_ERROR(kLogger, "조인트 %s는 명령 인터페이스가 1개여야 한다", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    const auto & ci = j.command_interfaces[0].name;
    try {
      if (ci == hardware_interface::HW_IF_POSITION) {
        Steering s;
        s.joint = j.name;
        s.id = static_cast<uint8_t>(std::stoi(j.parameters.at("rmd_id")));
        s.dir = direction(param(j.parameters, "direction", "1"));
        s.zero_deg = std::stod(param(j.parameters, "zero_offset_deg", "0"));
        const auto & cmd_if = j.command_interfaces[0];
        if (!cmd_if.min.empty()) {
          s.min_deg = std::stod(cmd_if.min) * kRadToDeg;
        }
        if (!cmd_if.max.empty()) {
          s.max_deg = std::stod(cmd_if.max) * kRadToDeg;
        }
        if (s.id < 1 || s.id > rmd::kMaxId || !rmd_ids.insert(s.id).second) {
          RCLCPP_ERROR(kLogger, "%s: rmd_id %d가 범위(1~32) 밖이거나 중복이다", j.name.c_str(), s.id);
          return CallbackReturn::ERROR;
        }
        steering_.push_back(s);
      } else if (ci == hardware_interface::HW_IF_VELOCITY) {
        Wheel w;
        w.joint = j.name;
        w.md_id = static_cast<uint8_t>(std::stoi(j.parameters.at("md_id")));
        w.channel = std::stoi(j.parameters.at("md_channel"));
        w.dir = direction(param(j.parameters, "direction", "1"));
        if (w.md_id < 1 || w.md_id > 253 || (w.channel != 1 && w.channel != 2) ||
          !md_channels.insert({w.md_id, w.channel}).second)
        {
          RCLCPP_ERROR(kLogger, "%s: md_id는 1~253, md_channel은 1 또는 2이고 (md_id, channel)이 겹치면 안 된다",
            j.name.c_str());
          return CallbackReturn::ERROR;
        }
        md_ids.insert(w.md_id);
        wheels_.push_back(w);
      } else {
        RCLCPP_ERROR(kLogger, "조인트 %s: 지원하지 않는 명령 인터페이스 %s", j.name.c_str(), ci.c_str());
        return CallbackReturn::ERROR;
      }
    } catch (const std::exception & e) {
      RCLCPP_ERROR(kLogger, "조인트 %s 파라미터 오류 (rmd_id 또는 md_id/md_channel 필요): %s", j.name.c_str(), e.what());
      return CallbackReturn::ERROR;
    }
  }
  for (const auto id : md_ids) {
    Driver d;
    d.id = id;
    drivers_.push_back(d);
  }
  RCLCPP_INFO(
    kLogger, "조향 %zu개(%s), 바퀴 %zu개(RS485 %s @ %d bps, 드라이버 %zu대, 피드백 %s)", steering_.size(),
    can_->describe().c_str(), wheels_.size(), rs485_port_.c_str(), rs485_baudrate_, drivers_.size(),
    md_request_feedback_ ? "PID 4 요청" : "PID 207 응답");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> SwerveSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & s : steering_) {
    out.emplace_back(s.joint, hardware_interface::HW_IF_POSITION, &s.pos);
    out.emplace_back(s.joint, hardware_interface::HW_IF_VELOCITY, &s.vel);
  }
  for (auto & w : wheels_) {
    out.emplace_back(w.joint, hardware_interface::HW_IF_POSITION, &w.pos);
    out.emplace_back(w.joint, hardware_interface::HW_IF_VELOCITY, &w.vel);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> SwerveSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (auto & s : steering_) {
    out.emplace_back(s.joint, hardware_interface::HW_IF_POSITION, &s.cmd);
  }
  for (auto & w : wheels_) {
    out.emplace_back(w.joint, hardware_interface::HW_IF_VELOCITY, &w.cmd);
  }
  return out;
}

CallbackReturn SwerveSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!steering_.empty() && !can_->open(&err)) {
    RCLCPP_ERROR(kLogger, "%s", err.c_str());
    return CallbackReturn::ERROR;
  }
  if (!wheels_.empty() && !serial_.open(rs485_port_, rs485_baudrate_, &err)) {
    RCLCPP_ERROR(kLogger, "%s", err.c_str());
    can_->close();
    return CallbackReturn::ERROR;
  }
  if (!wheels_.empty()) {
    RCLCPP_INFO(kLogger, "RS485 %s @ %d bps 열림 (USB 저지연 모드 %s)", rs485_port_.c_str(), rs485_baudrate_,
      serial_.low_latency() ? "켬" : "지원 안 함");
  }
  if (!steering_.empty()) {
    RCLCPP_INFO(kLogger, "CAN 열림: %s", can_->describe().c_str());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_workers();
  can_->close();
  serial_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = Mode::kWaiting;
    fault_reason_.clear();
    activated_at_ = Clock::now();
    for (auto & s : steering_) {
      s.target_motor_deg = std::numeric_limits<double>::quiet_NaN();
      s.watchdog_pending = rmd_watchdog_ms_ > 0;
      s.watchdog_confirmed = false;
      s.watchdog_attempts = 0;
      s.watchdog_problem.clear();
    }
    for (auto & w : wheels_) {
      w.target_rpm = 0;
      w.rebase = true;
      w.prev_valid = false;
      w.enc_vel_valid = false;
    }
    for (auto & d : drivers_) {
      d.inspected = false;
      d.misses = 0;
      d.checked = false;
    }
  }
  running_ = true;
  if (!steering_.empty()) {
    can_thread_ = std::thread(&SwerveSystemHardware::can_loop, this);
  }
  if (!wheels_.empty()) {
    rs485_thread_ = std::thread(&SwerveSystemHardware::rs485_loop, this);
  }
  // 첫 응답(조향 각도·엔코더)과 시작 점검을 기다려 상태 인터페이스를 실제 값으로 채운 뒤 컨트롤러가 시작하게 한다
  const auto deadline = Clock::now() + startup_timeout_;
  while (Clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::string reason;
      const bool angles = std::all_of(steering_.begin(), steering_.end(), [](const Steering & s) {return s.angle_valid;});
      if (angles && all_healthy_locked(Clock::now(), &reason)) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  read(rclcpp::Time(0), rclcpp::Duration(0, 0));  // 상태 채우기 + supervise (시작 시간 초과면 FAULT)
  for (auto & s : steering_) {
    s.cmd = s.pos;
  }
  for (auto & w : wheels_) {
    w.cmd = 0.0;
  }
  start_ros_node();
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode_ == Mode::kWaiting) {
    enter_fault_locked("시작 시간 초과: " + fault_reason_);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn SwerveSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = Mode::kWaiting;  // 바퀴 0 rpm, 조향 새 목표 없음
    for (auto & w : wheels_) {
      w.target_rpm = 0;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(250));  // 0 rpm을 몇 번 보낼 시간 (RS485 한 주기 ≈ 60 ms)
  stop_workers();  // RS485 스레드는 끝날 때 0 rpm을 한 번 더 보낸다
  stop_ros_node();
  return CallbackReturn::SUCCESS;
}

void SwerveSystemHardware::stop_workers()
{
  running_ = false;
  if (can_thread_.joinable()) {
    can_thread_.join();
  }
  if (rs485_thread_.joinable()) {
    rs485_thread_.join();
  }
}

bool SwerveSystemHardware::all_healthy_locked(Clock::time_point now, std::string * reason) const
{
  std::ostringstream lost, pending, faults;
  for (const auto & s : steering_) {
    if (!s.seen || now - s.last_seen > comm_timeout_) {
      lost << " RMD" << int(s.id) << "(" << s.joint << ")";
      continue;
    }
    if (s.error != 0) {
      faults << " RMD" << int(s.id) << ": " << rmd::error_string(s.error) << ";";
    }
    if (!s.watchdog_problem.empty()) {
      faults << " RMD" << int(s.id) << ": " << s.watchdog_problem << ";";
    } else if (rmd_watchdog_ms_ > 0 && !s.watchdog_confirmed) {
      pending << " RMD" << int(s.id) << " 통신 끊김 보호(0xB3)";
    }
    if (s.angle_valid) {
      // 조향각이 조인트 범위를 크게 벗어났으면 멈춘다: 영점이 틀렸거나 전원을 껐다 켜며 다회전 각도가 바뀐 경우라
      // 그대로 명령하면 케이블을 한 바퀴 감을 수 있다 (README '전원 끄기 전')
      const double joint_deg = s.dir * (s.angle_centideg / 100.0 - s.zero_deg);
      if (joint_deg < s.min_deg - kSteeringRangeMarginDeg || joint_deg > s.max_deg + kSteeringRangeMarginDeg) {
        std::ostringstream o;
        o.setf(std::ios::fixed);
        o.precision(1);
        o << " RMD" << int(s.id) << ": 조향각 " << joint_deg << "°가 범위 밖(영점·다회전 각도 확인);";
        faults << o.str();
      }
    }
  }
  std::set<uint8_t> lost_md;
  for (const auto & w : wheels_) {
    if (!w.seen || now - w.last_seen > comm_timeout_) {
      lost_md.insert(w.md_id);
    } else if (w.state != 0) {
      faults << " MD" << int(w.md_id) << " MOT" << w.channel << ": " << md::state_string(w.state) << ";";
    }
  }
  for (const auto id : lost_md) {
    lost << " MD400T#" << int(id);
  }
  for (const auto & d : drivers_) {
    if (lost_md.count(d.id)) {
      continue;
    }
    if (!d.checked) {
      pending << " MD400T#" << int(d.id) << " 설정 점검";
    } else if (md_check_params_ && !d.config_problem.empty()) {
      faults << " " << d.config_problem << ";";
    }
  }
  const std::string l = lost.str(), p = pending.str(), f = faults.str();
  if (l.empty() && p.empty() && f.empty()) {
    return true;
  }
  if (reason) {
    std::string r;
    auto add = [&r](const std::string & title, const std::string & body) {
        if (!body.empty()) {
          r += (r.empty() ? "" : " / ") + title + body;
        }
      };
    add("응답 없음:", l);
    add("알람:", f);
    add("확인 중:", p);
    *reason = r;
  }
  return false;
}

void SwerveSystemHardware::enter_fault_locked(const std::string & reason)
{
  if (mode_ != Mode::kFault) {
    RCLCPP_ERROR(kLogger, "FAULT: %s → 바퀴 정지. 원인을 해결한 뒤 /swerve_hardware/reset을 호출한다", reason.c_str());
  }
  mode_ = Mode::kFault;
  fault_reason_ = reason;
  healthy_streak_ = false;
  for (auto & w : wheels_) {
    w.target_rpm = 0;
  }
}

void SwerveSystemHardware::enable_locked()
{
  for (auto & w : wheels_) {
    w.rebase = true;
  }
  for (auto & s : steering_) {
    // 재개 직후에는 측정 각도를 목표로 둔다 (write()가 다음 주기에 컨트롤러 목표로 바꾼다)
    if (s.angle_valid) {
      s.target_motor_deg = s.angle_centideg / 100.0;
    }
    s.release_cycles = kReleaseCycles;  // 0x80으로 0xA4 무시 상태를 푼 뒤 위치 명령 시작
  }
  mode_ = Mode::kEnabled;
  fault_reason_.clear();
  RCLCPP_INFO(kLogger, "ENABLED: 모든 모터 응답·시작 점검 정상, 명령 전달 시작");
}

void SwerveSystemHardware::supervise(Clock::time_point now)
{
  // 응답이 끊겼던 RMD는 전원이 다시 들어왔을 수 있다 → 통신 끊김 보호를 다시 확인한다
  for (auto & s : steering_) {
    if (s.seen && now - s.last_seen > comm_timeout_) {
      s.watchdog_confirmed = false;
    }
  }
  std::string reason;
  const bool healthy = all_healthy_locked(now, &reason);
  switch (mode_) {
    case Mode::kWaiting:
      if (healthy) {
        enable_locked();
      } else if (now - activated_at_ > startup_timeout_) {
        enter_fault_locked("시작 시간 초과: " + reason);
      } else {
        fault_reason_ = reason;
      }
      break;
    case Mode::kEnabled:
      if (!healthy) {
        enter_fault_locked(reason);
      }
      break;
    case Mode::kFault:
      if (!healthy) {
        fault_reason_ = reason;
        healthy_streak_ = false;
        for (auto & w : wheels_) {
          if (!w.seen || now - w.last_seen > comm_timeout_) {
            w.rebase = true;
          }
        }
      } else if (auto_recover_) {
        if (!healthy_streak_) {
          healthy_streak_ = true;
          healthy_since_ = now;
        } else if (now - healthy_since_ > std::chrono::seconds(1)) {
          RCLCPP_WARN(kLogger, "auto_recover: 1초 동안 정상이라 자동 재개");
          enable_locked();
        }
      } else {
        fault_reason_ = "원인 해소됨, /swerve_hardware/reset 호출 대기";
      }
      break;
  }
}

hardware_interface::return_type SwerveSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  for (auto & s : steering_) {
    if (s.angle_valid) {
      s.pos = s.dir * (s.angle_centideg / 100.0 - s.zero_deg) * kDegToRad;
    }
    s.vel = s.dir * s.speed_dps * kDegToRad;
  }
  const double rad_per_count = 2.0 * kPi / wheel_counts_per_rev_;
  for (auto & w : wheels_) {
    if (!w.fb_valid) {
      continue;
    }
    if (w.rebase) {
      // 기준은 이어 붙이기 전의 마지막 측정 위치 (이어 붙인 값을 기준으로 삼으면 끊긴 동안 계속 쌓인다)
      w.base_raw = w.raw_pos;
      w.base_pos = w.sample_pos;
      w.rebase = false;
    }
    w.sample_pos = w.base_pos + w.dir * static_cast<double>(count_diff(w.raw_pos, w.base_raw)) * rad_per_count;
    const double vel = w.enc_vel_valid ? w.dir * w.enc_vel_cps * rad_per_count : w.dir * w.rpm * 2.0 * kPi / 60.0;
    // 피드백은 약 60 ms마다 온다: 그 사이에는 마지막 측정 위치 + 속도 × 경과 시간 (다음 측정이 오면 그 값으로 맞춘다).
    // 피드백이 끊겼으면(이어 붙일 한도 초과) 마지막 측정 위치에 멈추고 속도는 0
    const double age = std::max(0.0, seconds(now - w.prev_time));
    if (age <= extrapolate_limit_s_) {
      w.pos = w.sample_pos + vel * age;
      w.vel = vel;
    } else {
      w.pos = w.sample_pos;
      w.vel = 0.0;
    }
  }
  supervise(now);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SwerveSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const bool enabled = mode_ == Mode::kEnabled;
  for (auto & s : steering_) {
    if (enabled && std::isfinite(s.cmd)) {
      s.target_motor_deg = s.dir * s.cmd * kRadToDeg + s.zero_deg;
    }
  }
  for (auto & w : wheels_) {
    double rpm = std::isfinite(w.cmd) ? w.dir * w.cmd * 60.0 / (2.0 * kPi) : 0.0;
    rpm = std::clamp(rpm, -static_cast<double>(max_wheel_rpm_), static_cast<double>(max_wheel_rpm_));
    w.target_rpm = enabled ? static_cast<int16_t>(std::lround(rpm)) : 0;
  }
  return hardware_interface::return_type::OK;
}

// ---------------------------------------------------------------- CAN (RMD-X8 조향)

void SwerveSystemHardware::can_loop()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / can_rate_hz_));
  auto next = Clock::now();
  Clock::time_point last_reopen{};
  std::string last_open_error;
  int send_failures = 0;
  for (uint64_t cycle = 0; running_; ++cycle) {
    next += period;
    if (next < Clock::now() - period) {
      next = Clock::now();
    }
    if (!can_->is_open()) {
      if (Clock::now() - last_reopen > std::chrono::seconds(1)) {
        last_reopen = Clock::now();
        std::string err;
        if (can_->open(&err)) {
          RCLCPP_INFO(kLogger, "CAN 다시 열림: %s", can_->describe().c_str());
          last_open_error.clear();
        } else if (err != last_open_error) {
          RCLCPP_ERROR(kLogger, "%s", err.c_str());
          last_open_error = err;
        }
      }
      std::this_thread::sleep_until(next);
      continue;
    }
    struct Out { uint8_t id; double target; bool reset; bool watchdog; bool release; bool hold; };
    std::vector<Out> outs;
    bool enabled;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      enabled = mode_ == Mode::kEnabled;
      const auto now = Clock::now();
      for (auto & s : steering_) {
        // 0xB3 확인이 안 된 모터는 0.5 s마다 (최대 kWatchdogAttempts번) 다시 보낸다
        const bool alive = s.seen && now - s.last_seen <= comm_timeout_;
        if (rmd_watchdog_ms_ > 0 && !s.watchdog_confirmed && alive && cycle % 50 == 0 &&
          s.watchdog_attempts < kWatchdogAttempts)
        {
          s.watchdog_pending = true;
        }
        if (s.watchdog_pending) {
          ++s.watchdog_attempts;
        }
        const bool release = enabled && s.release_cycles == kReleaseCycles;
        const bool hold = enabled && s.release_cycles > 0;
        if (hold) {
          --s.release_cycles;
        }
        outs.push_back({s.id, s.target_motor_deg, s.reset_pending, s.watchdog_pending, release, hold});
        s.reset_pending = false;
        s.watchdog_pending = false;
      }
      ++can_cycles_;
    }
    std::vector<CanFrame> tx;
    tx.reserve(outs.size() * 3 + 1);
    for (const auto & o : outs) {
      if (o.reset) {
        tx.push_back(rmd::simple(o.id, rmd::kSystemReset));
        continue;
      }
      if (o.watchdog) {
        tx.push_back(rmd::comm_watchdog(o.id, rmd_watchdog_ms_));
      }
      if (o.release) {
        tx.push_back(rmd::simple(o.id, rmd::kMotorShutdown));
      }
      if (enabled && !o.hold && std::isfinite(o.target)) {
        const auto centi = static_cast<int32_t>(std::lround(o.target * 100.0));
        tx.push_back(rmd::absolute_position(o.id, centi, steering_max_speed_dps_));
      }
      tx.push_back(rmd::simple(o.id, rmd::kReadMultiTurnAngle));
    }
    if (cycle % 5 == 0 && !outs.empty()) {  // 상태(전압·온도·오류)는 모터마다 돌아가며
      tx.push_back(rmd::simple(outs[(cycle / 5) % outs.size()].id, rmd::kReadStatus1));
    }
    const bool ok = can_->send(tx);
    send_failures = ok ? 0 : send_failures + 1;
    if (send_failures > 20) {
      RCLCPP_ERROR(kLogger, "CAN 송신이 계속 실패한다 (버스 오프·어댑터 분리?) → 다시 연다");
      can_->close();
      send_failures = 0;
      continue;
    }
    const auto rx_deadline = next - period / 5;
    CanFrame f;
    while (Clock::now() < rx_deadline && can_->is_open()) {
      const int wait_ms = static_cast<int>(
        std::max<int64_t>(0, std::chrono::duration_cast<std::chrono::milliseconds>(rx_deadline - Clock::now()).count()));
      if (!can_->receive(f, wait_ms)) {
        if (wait_ms == 0) {
          break;
        }
        continue;
      }
      const auto id = rmd::reply_motor_id(f);
      if (!id) {
        continue;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto & s : steering_) {
        if (s.id != *id) {
          continue;
        }
        s.seen = true;
        s.last_seen = Clock::now();
        switch (f.data[0]) {
          case rmd::kAbsolutePosition:
          case rmd::kReadStatus2:
          case rmd::kSpeedControl: {
            const auto r = rmd::parse_motion_reply(f);
            s.speed_dps = r.speed_dps;
            s.temperature = r.temperature;
            s.current_a = r.current_a;
            break;
          }
          case rmd::kReadMultiTurnAngle:
            s.angle_centideg = rmd::parse_multi_turn_angle(f);
            s.angle_valid = true;
            break;
          case rmd::kReadStatus1: {
            const auto st = rmd::parse_status1(f);
            s.temperature = st.motor_temperature;
            s.voltage = st.voltage;
            s.error = st.error;
            break;
          }
          case rmd::kCommWatchdog: {
            // 응답은 보낸 프레임과 같아야 한다 (실물 시험 프로그램)과 같은 기준)
            const auto expected = rmd::comm_watchdog(s.id, rmd_watchdog_ms_);
            if (f.data == expected.data) {
              if (!s.watchdog_confirmed) {
                RCLCPP_INFO(kLogger, "RMD%d: 통신 끊김 보호 %u ms 확인", s.id, rmd_watchdog_ms_);
              }
              s.watchdog_confirmed = true;
              s.watchdog_problem.clear();
            } else {
              s.watchdog_confirmed = false;
              s.watchdog_problem = "통신 끊김 보호(0xB3) 응답이 " + std::to_string(rmd::parse_multi_turn_angle(f)) +
                " ms (보낸 값 " + std::to_string(rmd_watchdog_ms_) + " ms)";
            }
            break;
          }
          default:
            break;
        }
      }
    }
    std::this_thread::sleep_until(next);
  }
}

// ---------------------------------------------------------------- RS485 (MD400T 구동)

bool SwerveSystemHardware::md_send(const std::vector<uint8_t> & packet)
{
  if (!serial_.write_all(packet)) {
    RCLCPP_ERROR(kLogger, "RS485 쓰기 실패 (변환기 분리?) → 포트를 다시 연다");
    serial_.close();
    return false;
  }
  // 응답 없는 패킷: 전송 시간 + 4 ms 쉰 뒤 다음 패킷 (시험 프로그램 bus.py와 같다)
  const double line_s = 10.0 * static_cast<double>(packet.size()) / rs485_baudrate_;
  std::this_thread::sleep_for(std::chrono::duration<double>(line_s + 0.004));
  return true;
}

std::optional<std::vector<uint8_t>> SwerveSystemHardware::md_wait(
  md::Parser & parser, uint8_t id, uint8_t pid, int timeout_ms)
{
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
  uint8_t buf[128];
  while (Clock::now() < deadline) {
    const int wait_ms = static_cast<int>(std::max<int64_t>(
      1, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count()));
    const int n = serial_.read_some(buf, sizeof(buf), wait_ms);
    if (n < 0) {
      RCLCPP_ERROR(kLogger, "RS485 읽기 오류 (변환기 분리?) → 포트를 다시 연다");
      serial_.close();
      return std::nullopt;
    }
    parser.feed(buf, static_cast<std::size_t>(n));
    while (auto p = parser.next()) {
      // 우리가 보낸 패킷의 에코(TMID = PC), 쓰기 ACK(PID 7), 다른 드라이버 응답은 버린다
      if (p->tmid == md::kMidDriver && p->id == id && p->pid == pid) {
        return p->data;
      }
    }
  }
  return std::nullopt;
}

std::optional<std::vector<uint8_t>> SwerveSystemHardware::md_query(md::Parser & parser, uint8_t id, uint8_t pid)
{
  if (!serial_.write_all(md::request_pid(md_pc_mid_, id, pid))) {
    RCLCPP_ERROR(kLogger, "RS485 쓰기 실패 (변환기 분리?) → 포트를 다시 연다");
    serial_.close();
    return std::nullopt;
  }
  // 요청 7바이트 + 응답 최대 24바이트의 전송 시간 + 드라이버 처리 여유
  const int timeout_ms = static_cast<int>(std::ceil(31.0 * 10.0 / rs485_baudrate_ * 1000.0)) + 25;
  auto data = md_wait(parser, id, pid, timeout_ms);
  if (data) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));  // 반이중 전환 여유
  }
  return data;
}

void SwerveSystemHardware::md_check_bus_idle()
{
  // 다른 장치(MDAS 연속 송신 등)가 버스를 쓰고 있으면 응답이 섞인다 (시험 프로그램 bus.py와 같은 확인)
  serial_.flush_input();
  uint8_t buf[64];
  std::size_t got = 0;
  const auto end = Clock::now() + std::chrono::milliseconds(220);
  while (Clock::now() < end && serial_.is_open()) {
    const int n = serial_.read_some(buf, sizeof(buf), 20);
    if (n < 0) {
      serial_.close();
      return;
    }
    got += static_cast<std::size_t>(n);
  }
  if (got > 0) {
    RCLCPP_ERROR(kLogger, "RS485 버스에 다른 송신이 있다 (%zu바이트/0.22 s): MDAS의 연속 송신(BC)을 끄고 "
      "다른 제어 프로그램을 닫는다", got);
  }
}

bool SwerveSystemHardware::md_inspect(md::Parser & parser, Driver & d)
{
  const auto model = md_query(parser, d.id, md::kModel);
  if (!model) {
    return false;
  }
  std::string name;
  const bool is_md400t = md::is_md400t(*model, &name);
  std::map<uint8_t, int> values;
  for (const auto & p : md::startup_params()) {
    const auto r = md_query(parser, d.id, p.pid);
    if (!serial_.is_open()) {
      return false;
    }
    if (!r) {
      return false;  // 다음 주기에 다시
    }
    if (r->size() == p.size) {
      values[p.pid] = md::little_endian(*r);
    }
  }
  std::string problem = md::check_startup_params(d.id, values);
  if (!is_md400t) {
    problem = "MD400T#" + std::to_string(d.id) + " 모델 확인 실패 ('" + name + "')" +
      (problem.empty() ? "" : "; " + problem);
  }
  d.inspected = true;
  d.misses = 0;
  std::lock_guard<std::mutex> lock(mutex_);
  d.checked = true;
  d.model = name;
  d.config_problem = problem;
  const auto watch = values.find(md::kComWatchDelay);
  RCLCPP_INFO(kLogger, "MD400T#%d 점검: 모델 '%s', 통신 감시(PID 185) %s", d.id, name.c_str(),
    watch == values.end() ? "읽기 실패" : (std::to_string(watch->second * 100) + " ms").c_str());
  if (!problem.empty()) {
    if (md_check_params_) {
      RCLCPP_ERROR(kLogger, "%s", problem.c_str());
    } else {
      RCLCPP_WARN(kLogger, "%s (md_check_params: false라 무시)", problem.c_str());
    }
  }
  return true;
}

void SwerveSystemHardware::md_store_feedback(uint8_t id, const md::PntMainData & fb)
{
  const auto t = Clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  const double max_cps = 2.0 * max_wheel_rpm_ / 60.0 * wheel_counts_per_rev_ * 4.0;  // 이보다 빠르면 카운트 점프
  for (auto & w : wheels_) {
    if (w.md_id != id) {
      continue;
    }
    const auto & c = fb.ch[w.channel - 1];
    w.enc_vel_valid = false;
    if (w.prev_valid) {
      const double dt = seconds(t - w.prev_time);
      const double cps = dt > 0.0 ? count_diff(c.position, w.prev_raw) / dt : 0.0;
      if (dt > 0.005 && dt < 0.5 && std::abs(cps) < max_cps) {
        w.enc_vel_cps = cps;
        w.enc_vel_valid = true;
        // 1회전 카운트 추정: 엔코더 속도 / (rpm / 60). 같은 방향 10 rpm 이상, 등속(두 피드백 rpm 차 ≤ 5%)일 때만.
        // 가감속 중에는 드라이버 rpm(순간값)과 카운트 차(구간 평균)가 어긋나 추정이 크게 틀린다 (실물에서 12138 오경고)
        const double rpm_avg = 0.5 * (c.rpm + w.prev_rpm);
        if (std::abs(rpm_avg) >= 10.0 && c.rpm * w.prev_rpm > 0 &&
          std::abs(c.rpm - w.prev_rpm) <= 0.05 * std::abs(rpm_avg) + 1.0)
        {
          const double est = std::abs(cps) * 60.0 / std::abs(rpm_avg);
          w.cpr_estimate = w.cpr_samples == 0 ? est : 0.8 * w.cpr_estimate + 0.2 * est;
          ++w.cpr_samples;
          if (w.cpr_samples >= 20 && !w.cpr_warned &&
            std::abs(w.cpr_estimate / wheel_counts_per_rev_ - 1.0) > 0.25)
          {
            w.cpr_warned = true;
            RCLCPP_WARN(kLogger, "%s: 엔코더 1회전 카운트가 약 %.0f로 보인다 (설정 wheel_counts_per_rev %.0f) → "
              "odom 거리 비율이 틀린다. hardware.yaml을 확인한다", w.joint.c_str(), w.cpr_estimate,
              wheel_counts_per_rev_);
          }
        }
      }
    }
    w.prev_valid = true;
    w.prev_raw = c.position;
    w.prev_rpm = c.rpm;
    w.prev_time = t;  // 마지막 피드백 시각 (read()가 위치를 이어 붙이는 기준)
    w.rpm = c.rpm;
    w.current = c.current;
    w.state = c.state;
    w.raw_pos = c.position;
    w.fb_valid = true;
    w.seen = true;
    w.last_seen = t;
  }
}

void SwerveSystemHardware::rs485_loop()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rs485_rate_hz_));
  md::Parser parser;
  auto next = Clock::now();
  Clock::time_point last_reopen{}, last_cycle{};
  std::string last_open_error;
  bool fresh_port = true;
  while (running_) {
    next += period;
    if (next < Clock::now() - period) {
      next = Clock::now();
    }
    if (!serial_.is_open()) {
      for (auto & d : drivers_) {
        d.inspected = false;
      }
      if (Clock::now() - last_reopen > std::chrono::seconds(1)) {
        last_reopen = Clock::now();
        std::string err;
        if (serial_.open(rs485_port_, rs485_baudrate_, &err)) {
          RCLCPP_INFO(kLogger, "RS485 %s 다시 열림", rs485_port_.c_str());
          last_open_error.clear();
          fresh_port = true;
        } else if (err != last_open_error) {
          RCLCPP_ERROR(kLogger, "%s", err.c_str());
          last_open_error = err;
        }
      }
      std::this_thread::sleep_until(next);
      continue;
    }
    if (fresh_port) {
      md_check_bus_idle();
      parser.clear();
      fresh_port = false;
    }
    // 1) 시작 점검 (모델명·설정·통신 감시) — 처음, 응답이 끊겼다 돌아온 뒤, reset 요청 시
    for (auto & d : drivers_) {
      bool recheck = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        recheck = !d.checked;
      }
      if ((!d.inspected || recheck) && running_ && serial_.is_open()) {
        md_inspect(parser, d);
      }
    }
    if (!serial_.is_open()) {
      continue;
    }
    // 2) 속도 명령 (드라이버마다 두 채널)
    std::vector<std::array<int16_t, 2>> rpm(drivers_.size(), {0, 0});
    std::vector<bool> alarm_reset(drivers_.size(), false);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (std::size_t i = 0; i < drivers_.size(); ++i) {
        for (const auto & w : wheels_) {
          if (w.md_id == drivers_[i].id) {
            rpm[i][w.channel - 1] = w.target_rpm;
          }
        }
        alarm_reset[i] = drivers_[i].alarm_reset_pending;
        drivers_[i].alarm_reset_pending = false;
      }
    }
    for (std::size_t i = 0; i < drivers_.size() && serial_.is_open(); ++i) {
      if (alarm_reset[i]) {
        md_send(md::command(md_pc_mid_, drivers_[i].id, md::kCmdAlarmReset));
      }
    }
    // 3) 피드백
    std::vector<bool> got(drivers_.size(), false);
    if (md_request_feedback_) {
      // 시험 프로그램과 같은 순서: 두 드라이버에 PID 207(응답 없음) → 각각 PID 210 요청
      for (std::size_t i = 0; i < drivers_.size() && serial_.is_open(); ++i) {
        md_send(md::pnt_velocity_command(md_pc_mid_, drivers_[i].id, rpm[i][0], rpm[i][1], false));
      }
      for (std::size_t i = 0; i < drivers_.size() && serial_.is_open(); ++i) {
        if (const auto data = md_query(parser, drivers_[i].id, md::kPntMainData)) {
          md::Packet p;
          p.pid = md::kPntMainData;
          p.data = *data;
          if (const auto fb = md::parse_pnt_main_data(p)) {
            md_store_feedback(drivers_[i].id, *fb);
            got[i] = true;
          }
        }
      }
    } else {
      // PID 207의 D6 = 2로 PID 210 응답을 받는다 (실물 미확인 방식)
      for (std::size_t i = 0; i < drivers_.size() && serial_.is_open(); ++i) {
        if (!serial_.write_all(md::pnt_velocity_command(md_pc_mid_, drivers_[i].id, rpm[i][0], rpm[i][1], true))) {
          serial_.close();
          break;
        }
        const int timeout_ms = static_cast<int>(std::ceil(37.0 * 10.0 / rs485_baudrate_ * 1000.0)) + 25;
        const auto data = md_wait(parser, drivers_[i].id, md::kPntMainData, timeout_ms);
        if (data) {
          std::this_thread::sleep_for(std::chrono::milliseconds(2));  // 반이중 전환 여유 (md_query와 같다)
        }
        if (data) {
          md::Packet p;
          p.pid = md::kPntMainData;
          p.data = *data;
          if (const auto fb = md::parse_pnt_main_data(p)) {
            md_store_feedback(drivers_[i].id, *fb);
            got[i] = true;
          }
        }
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (std::size_t i = 0; i < drivers_.size(); ++i) {
        auto & d = drivers_[i];
        if (got[i]) {
          d.misses = 0;
          continue;
        }
        ++rs485_timeouts_;
        for (auto & w : wheels_) {
          if (w.md_id == d.id) {
            w.prev_valid = false;  // 재부팅이면 카운트가 0부터: 속도 계산에 쓰지 않는다
          }
        }
        if (++d.misses >= kMdMissesBeforeRecheck) {
          d.inspected = false;  // 재부팅이었을 수 있다: 돌아오면 설정부터 다시 읽는다 (판정은 comm_timeout_ms 기준)
        }
      }
      ++rs485_cycles_;
      const auto now = Clock::now();
      if (last_cycle != Clock::time_point{}) {
        const double hz = 1.0 / std::max(1e-3, seconds(now - last_cycle));
        rs485_cycle_hz_ = rs485_cycle_hz_ == 0.0 ? hz : 0.9 * rs485_cycle_hz_ + 0.1 * hz;
      }
      last_cycle = now;
    }
    std::this_thread::sleep_until(next);
  }
  // 끝낼 때 0 rpm을 두 번 보낸다 (드라이버 통신 감시 PID 185도 0.5 s 뒤 멈추지만 바로 세운다)
  for (int k = 0; k < 2 && serial_.is_open(); ++k) {
    for (const auto & d : drivers_) {
      if (serial_.is_open()) {
        md_send(md::pnt_velocity_command(md_pc_mid_, d.id, 0, 0, false));
      }
    }
  }
}

// ---------------------------------------------------------------- reset 서비스·진단

bool SwerveSystemHardware::request_reset(std::string * message)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ == Mode::kEnabled) {
      *message = "이미 ENABLED";
      return true;
    }
    for (auto & s : steering_) {
      if (s.error != 0 && rmd::is_latched_error(s.error)) {
        s.reset_pending = true;  // 재시작해야 풀리는 오류 → 0x76
      }
      if (rmd_watchdog_ms_ > 0 && !s.watchdog_confirmed) {
        s.watchdog_pending = true;
        s.watchdog_attempts = 0;
        s.watchdog_problem.clear();
      }
    }
    for (auto & d : drivers_) {
      d.alarm_reset_pending = true;
      if (!d.config_problem.empty()) {
        d.checked = false;  // 설정을 고쳤을 수 있다 → 다시 읽는다
      }
    }
  }
  // 장치 리셋이 반영되고 응답·점검이 다시 오기를 기다린다 (RS485 점검은 드라이버당 약 0.2 s)
  const auto deadline = Clock::now() + std::chrono::milliseconds(3000);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  while (Clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::string reason;
      if (all_healthy_locked(Clock::now(), &reason)) {
        enable_locked();
        *message = "ENABLED로 재개";
        return true;
      }
      *message = reason;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  *message = "재개 실패: " + *message;
  return false;
}

void SwerveSystemHardware::start_ros_node()
{
  if (node_) {
    return;
  }
  node_ = std::make_shared<rclcpp::Node>("swerve_hardware");
  diag_pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  reset_srv_ = node_->create_service<std_srvs::srv::Trigger>(
    "~/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      res->success = request_reset(&res->message);
      RCLCPP_INFO(kLogger, "reset 요청: %s (%s)", res->success ? "성공" : "실패", res->message.c_str());
    });
  diag_timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() {publish_diagnostics();});
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  executor_thread_ = std::thread([this]() {executor_->spin();});
}

void SwerveSystemHardware::stop_ros_node()
{
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
  diag_timer_.reset();
  reset_srv_.reset();
  diag_pub_.reset();
  executor_.reset();
  node_.reset();
}

void SwerveSystemHardware::publish_diagnostics()
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  using diagnostic_msgs::msg::KeyValue;
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = node_->now();
  auto kv = [](const std::string & k, const std::string & v) {KeyValue x; x.key = k; x.value = v; return x;};
  auto fixed = [](double v, int digits) {
      std::ostringstream o;
      o.setf(std::ios::fixed);
      o.precision(digits);
      o << v;
      return o.str();
    };
  const auto now = Clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  DiagnosticStatus top;
  top.name = "airo_swerve: 하드웨어";
  top.hardware_id = "airo_swerve";
  switch (mode_) {
    case Mode::kEnabled: top.level = DiagnosticStatus::OK; top.message = "ENABLED"; break;
    case Mode::kWaiting: top.level = DiagnosticStatus::WARN; top.message = "WAITING: " + fault_reason_; break;
    case Mode::kFault: top.level = DiagnosticStatus::ERROR; top.message = "FAULT: " + fault_reason_; break;
  }
  top.values.push_back(kv("mode", mode_ == Mode::kEnabled ? "ENABLED" : mode_ == Mode::kFault ? "FAULT" : "WAITING"));
  top.values.push_back(kv("can", can_->describe() + (can_->is_open() ? "" : " (닫힘)")));
  top.values.push_back(kv("can_cycles", std::to_string(can_cycles_)));
  top.values.push_back(kv("rs485", rs485_port_ + " @ " + std::to_string(rs485_baudrate_) + " bps" +
    (serial_.is_open() ? "" : " (닫힘)")));
  top.values.push_back(kv("rs485_rate_hz", fixed(rs485_cycle_hz_, 1)));
  top.values.push_back(kv("rs485_cycles", std::to_string(rs485_cycles_)));
  top.values.push_back(kv("rs485_timeouts", std::to_string(rs485_timeouts_)));
  arr.status.push_back(top);
  for (const auto & d : drivers_) {
    DiagnosticStatus st;
    st.name = "airo_swerve: 구동 드라이버 MD400T#" + std::to_string(d.id);
    st.hardware_id = "MD400T ID " + std::to_string(d.id);
    st.level = !d.checked ? DiagnosticStatus::WARN : d.config_problem.empty() ? DiagnosticStatus::OK :
      md_check_params_ ? DiagnosticStatus::ERROR : DiagnosticStatus::WARN;
    st.message = !d.checked ? "설정 점검 전" : d.config_problem.empty() ? "정상" : d.config_problem;
    st.values.push_back(kv("model", d.model));
    arr.status.push_back(st);
  }
  for (const auto & s : steering_) {
    DiagnosticStatus st;
    st.name = "airo_swerve: 조향 " + s.joint;
    st.hardware_id = "RMD-X8 ID " + std::to_string(s.id);
    const bool alive = s.seen && now - s.last_seen <= comm_timeout_;
    st.level = !alive || s.error || !s.watchdog_problem.empty() ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
    st.message = !alive ? "응답 없음" : !s.watchdog_problem.empty() ? s.watchdog_problem : rmd::error_string(s.error);
    st.values.push_back(kv("angle_deg", fixed(s.angle_centideg / 100.0, 2)));
    st.values.push_back(kv("target_deg", fixed(s.target_motor_deg, 2)));
    st.values.push_back(kv("comm_watchdog", rmd_watchdog_ms_ == 0 ? "끔" :
      (s.watchdog_confirmed ? std::to_string(rmd_watchdog_ms_) + " ms 확인" : "확인 전")));
    st.values.push_back(kv("voltage", fixed(s.voltage, 1)));
    st.values.push_back(kv("temperature", std::to_string(s.temperature)));
    st.values.push_back(kv("current_a", fixed(s.current_a, 2)));
    arr.status.push_back(st);
  }
  for (const auto & w : wheels_) {
    DiagnosticStatus st;
    st.name = "airo_swerve: 바퀴 " + w.joint;
    st.hardware_id = "MD400T ID " + std::to_string(w.md_id) + " MOT" + std::to_string(w.channel);
    const bool alive = w.seen && now - w.last_seen <= comm_timeout_;
    st.level = !alive ? DiagnosticStatus::ERROR : w.state ? DiagnosticStatus::ERROR : DiagnosticStatus::OK;
    st.message = !alive ? "응답 없음" : md::state_string(w.state);
    st.values.push_back(kv("rpm", std::to_string(w.rpm)));
    st.values.push_back(kv("target_rpm", std::to_string(w.target_rpm)));
    st.values.push_back(kv("current_a", fixed(w.current / 10.0, 1)));
    st.values.push_back(kv("encoder", std::to_string(w.raw_pos)));
    st.values.push_back(kv("counts_per_rev_estimate",
      w.cpr_samples > 0 ? fixed(w.cpr_estimate, 0) : std::string("측정 전 (10 rpm 이상 주행 필요)")));
    arr.status.push_back(st);
  }
  diag_pub_->publish(arr);
}

}  // namespace airo_swerve_base

PLUGINLIB_EXPORT_CLASS(airo_swerve_base::SwerveSystemHardware, hardware_interface::SystemInterface)
