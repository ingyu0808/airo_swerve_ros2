// 리눅스 통신 수단. ROS 의존 없음.
//   CAN  : SocketCan (커널 드라이버가 있는 어댑터: candleLight/gs_usb, PEAK 등)
//          ZlgCan    (ZLG USBCAN-I/II 계열. MYACTUATOR 설정 프로그램과 실물 시험 프로그램 시험 프로그램이 쓴 어댑터.
//                     리눅스에는 커널 드라이버가 없어 ZLG가 배포하는 VCI 라이브러리(libusbcan.so)를 dlopen으로 부른다)
//   RS485: SerialPort (termios, USB-RS485 변환기)
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "airo_swerve_base/rmd_protocol.hpp"

namespace airo_swerve_base
{

/// RMD 조향 모터와 주고받는 CAN 채널. 한 스레드(can_loop)만 쓴다.
class CanBus
{
public:
  virtual ~CanBus() = default;
  virtual bool open(std::string * error) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  /// 프레임을 모두 보냈으면 true (ZLG는 한 번의 USB 전송으로 묶어 보낸다)
  virtual bool send(const std::vector<CanFrame> & frames) = 0;
  /// timeout_ms 안에 표준 데이터 프레임이 오면 true
  virtual bool receive(CanFrame & frame, int timeout_ms) = 0;
  /// 로그용 설명 (예: "SocketCAN can0")
  virtual std::string describe() const = 0;
};

class SocketCan : public CanBus
{
public:
  /// reply_filter면 RMD 응답 ID(0x240~0x27F)만 받는다
  explicit SocketCan(std::string ifname, bool reply_filter = true);
  ~SocketCan() override;
  bool open(std::string * error) override;
  void close() override;
  bool is_open() const override { return fd_ >= 0; }
  bool send(const std::vector<CanFrame> & frames) override;
  bool receive(CanFrame & frame, int timeout_ms) override;
  std::string describe() const override { return "SocketCAN " + ifname_; }

private:
  std::string ifname_;
  bool reply_filter_;
  int fd_{-1};
};

struct ZlgCanConfig
{
  std::string library{"libusbcan.so"};  // dlopen 경로 (이름만 쓰면 LD_LIBRARY_PATH·ldconfig 경로에서 찾는다)
  uint32_t device_type{3};              // 3 = USBCAN-I(채널 1개), 4 = USBCAN-II(채널 2개)
  uint32_t device_index{0};             // 같은 종류 어댑터가 여러 개일 때 순서
  uint32_t channel{0};                  // CAN0
  uint32_t bitrate{1000000};            // 1000000, 500000, 250000, 125000
};

/// ZLG VCI API(VCI_OpenDevice/InitCAN/StartCAN/Transmit/Receive/ResetCAN/CloseDevice)를 dlopen으로 쓴다.
/// 구조체 배치와 비트 타이밍은 실물 시험 프로그램(실기에서 동작 확인)와 같다.
class ZlgCan : public CanBus
{
public:
  explicit ZlgCan(ZlgCanConfig config);
  ~ZlgCan() override;
  bool open(std::string * error) override;
  void close() override;
  bool is_open() const override { return open_; }
  bool send(const std::vector<CanFrame> & frames) override;
  bool receive(CanFrame & frame, int timeout_ms) override;
  std::string describe() const override;

  /// 비트레이트 → (Timing0, Timing1). 지원하지 않으면 false
  static bool bit_timing(uint32_t bitrate, uint8_t * timing0, uint8_t * timing1);

private:
  struct Api;
  bool load(std::string * error);
  bool poll_device();

  ZlgCanConfig cfg_;
  void * lib_{nullptr};
  std::unique_ptr<Api> api_;
  bool open_{false};
  std::deque<CanFrame> pending_;
};

/// hardware.yaml의 can_backend 값으로 만든다. 모르는 값이면 nullptr
std::unique_ptr<CanBus> make_can_bus(
  const std::string & backend, const std::string & socketcan_interface, const ZlgCanConfig & zlg);

class SerialPort
{
public:
  ~SerialPort();
  /// 8N1 원시 모드. USB 직렬 변환기(FTDI 등)는 저지연 모드를 켠다 (안 되면 그냥 진행)
  bool open(const std::string & path, int baudrate, std::string * error);
  void close();
  bool is_open() const { return fd_ >= 0; }
  bool write_all(const std::vector<uint8_t> & bytes);
  /// timeout_ms 안에 읽은 바이트 수 (0 = 시간 초과, -1 = 오류)
  int read_some(uint8_t * buf, std::size_t n, int timeout_ms);
  void flush_input();
  bool low_latency() const { return low_latency_; }

private:
  int fd_{-1};
  bool low_latency_{false};
};

}  // namespace airo_swerve_base
