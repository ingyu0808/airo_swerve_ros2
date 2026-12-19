#include "airo_swerve_base/transports.hpp"

#include <dlfcn.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/serial.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>
#include <type_traits>

namespace airo_swerve_base
{

// ---------------------------------------------------------------- SocketCAN

SocketCan::SocketCan(std::string ifname, bool reply_filter)
: ifname_(std::move(ifname)), reply_filter_(reply_filter) {}

SocketCan::~SocketCan() { close(); }

bool SocketCan::open(std::string * error)
{
  close();
  fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd_ < 0) {
    if (error) {*error = std::string("CAN 소켓 생성 실패: ") + std::strerror(errno);}
    return false;
  }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    if (error) {*error = "CAN 인터페이스 '" + ifname_ + "'가 없다: " + std::strerror(errno) +
                       " (ip link로 확인, 어댑터 연결·bitrate 1000000·up 필요. ZLG USBCAN이면 can_backend: zlg)";}
    close();
    return false;
  }
  if (reply_filter_) {
    can_filter f{};
    f.can_id = rmd::kReplyBase;
    f.can_mask = 0x7C0 | CAN_EFF_FLAG | CAN_RTR_FLAG;  // 0x240~0x27F, 표준 데이터 프레임만
    ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &f, sizeof(f));
  }
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    if (error) {*error = std::string("CAN bind 실패: ") + std::strerror(errno);}
    close();
    return false;
  }
  return true;
}

void SocketCan::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCan::send(const std::vector<CanFrame> & frames)
{
  if (fd_ < 0) {
    return false;
  }
  bool ok = true;
  for (const auto & frame : frames) {
    can_frame f{};
    f.can_id = frame.id & CAN_SFF_MASK;
    f.can_dlc = frame.len;
    std::memcpy(f.data, frame.data.data(), 8);
    bool sent = false;
    // 송신 버퍼가 잠깐 찼으면 한 번 더 기다린다
    for (int attempt = 0; attempt < 2 && !sent; ++attempt) {
      const ssize_t n = ::write(fd_, &f, sizeof(f));
      if (n == static_cast<ssize_t>(sizeof(f))) {
        sent = true;
        break;
      }
      if (errno != EAGAIN && errno != ENOBUFS) {
        break;
      }
      pollfd p{fd_, POLLOUT, 0};
      ::poll(&p, 1, 2);
    }
    ok &= sent;
  }
  return ok;
}

bool SocketCan::receive(CanFrame & frame, int timeout_ms)
{
  if (fd_ < 0) {
    return false;
  }
  pollfd p{fd_, POLLIN, 0};
  if (::poll(&p, 1, timeout_ms) <= 0 || !(p.revents & POLLIN)) {
    return false;
  }
  can_frame f{};
  const ssize_t n = ::read(fd_, &f, sizeof(f));
  if (n != static_cast<ssize_t>(sizeof(f)) || (f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG))) {
    return false;
  }
  frame.id = f.can_id & CAN_SFF_MASK;
  frame.len = f.can_dlc;
  std::memcpy(frame.data.data(), f.data, 8);
  return true;
}

// ---------------------------------------------------------------- ZLG VCI

namespace
{
// ZLG controlcan.h (리눅스판도 DWORD·UINT는 32비트)
struct VciInitConfig
{
  uint32_t AccCode;
  uint32_t AccMask;
  uint32_t Reserved;
  uint8_t Filter;
  uint8_t Timing0;
  uint8_t Timing1;
  uint8_t Mode;
};

struct VciCanObj
{
  uint32_t ID;
  uint32_t TimeStamp;
  uint8_t TimeFlag;
  uint8_t SendType;
  uint8_t RemoteFlag;
  uint8_t ExternFlag;
  uint8_t DataLen;
  uint8_t Data[8];
  uint8_t Reserved[3];
};
static_assert(sizeof(VciInitConfig) == 16, "VCI_INIT_CONFIG 배치");
static_assert(sizeof(VciCanObj) == 24, "VCI_CAN_OBJ 배치");

constexpr uint32_t kStatusOk = 1;
constexpr uint32_t kReceiveBatch = 64;
}  // namespace

struct ZlgCan::Api
{
  uint32_t (*OpenDevice)(uint32_t, uint32_t, uint32_t){nullptr};
  uint32_t (*CloseDevice)(uint32_t, uint32_t){nullptr};
  uint32_t (*InitCAN)(uint32_t, uint32_t, uint32_t, VciInitConfig *){nullptr};
  uint32_t (*StartCAN)(uint32_t, uint32_t, uint32_t){nullptr};
  uint32_t (*ResetCAN)(uint32_t, uint32_t, uint32_t){nullptr};
  uint32_t (*Transmit)(uint32_t, uint32_t, uint32_t, VciCanObj *, uint32_t){nullptr};
  uint32_t (*Receive)(uint32_t, uint32_t, uint32_t, VciCanObj *, uint32_t, int32_t){nullptr};
};

ZlgCan::ZlgCan(ZlgCanConfig config) : cfg_(std::move(config)) {}

ZlgCan::~ZlgCan()
{
  close();
  // 라이브러리는 내리지 않는다 (libusb 스레드가 남아 있을 수 있다)
}

bool ZlgCan::bit_timing(uint32_t bitrate, uint8_t * timing0, uint8_t * timing1)
{
  switch (bitrate) {
    case 1000000: *timing0 = 0x00; *timing1 = 0x14; return true;
    case 500000: *timing0 = 0x00; *timing1 = 0x1C; return true;
    case 250000: *timing0 = 0x01; *timing1 = 0x1C; return true;
    case 125000: *timing0 = 0x03; *timing1 = 0x1C; return true;
    default: return false;
  }
}

std::string ZlgCan::describe() const
{
  return "ZLG " + std::string(cfg_.device_type == 3 ? "USBCAN-I" : "USBCAN-II") + " #" +
         std::to_string(cfg_.device_index) + " CAN" + std::to_string(cfg_.channel) + " " +
         std::to_string(cfg_.bitrate / 1000) + " kbps (" + cfg_.library + ")";
}

bool ZlgCan::load(std::string * error)
{
  if (api_) {
    return true;
  }
  lib_ = ::dlopen(cfg_.library.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!lib_) {
    if (error) {
      *error = "ZLG CAN 라이브러리 '" + cfg_.library + "'를 열 수 없다: " + ::dlerror() +
               " → ZLG USBCAN 리눅스 드라이버(libusbcan.so)를 설치하고 hardware.yaml의 zlg_library에 경로를 쓴다"
               " (README '설치' 참고). SocketCAN 어댑터를 쓰면 can_backend: socketcan";
    }
    return false;
  }
  auto api = std::make_unique<Api>();
  auto bind = [&](auto & fn, const char * name) {
      fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(::dlsym(lib_, name));
      if (!fn && error) {
        *error = cfg_.library + "에 " + name + " 함수가 없다 (VCI API를 제공하는 ZLG 라이브러리가 아니다)";
      }
      return fn != nullptr;
    };
  if (!bind(api->OpenDevice, "VCI_OpenDevice") || !bind(api->CloseDevice, "VCI_CloseDevice") ||
    !bind(api->InitCAN, "VCI_InitCAN") || !bind(api->StartCAN, "VCI_StartCAN") ||
    !bind(api->ResetCAN, "VCI_ResetCAN") || !bind(api->Transmit, "VCI_Transmit") ||
    !bind(api->Receive, "VCI_Receive"))
  {
    return false;
  }
  api_ = std::move(api);
  return true;
}

bool ZlgCan::open(std::string * error)
{
  close();
  uint8_t t0 = 0, t1 = 0;
  if (!bit_timing(cfg_.bitrate, &t0, &t1)) {
    if (error) {*error = "ZLG CAN 비트레이트는 1000000, 500000, 250000, 125000 중 하나: " + std::to_string(cfg_.bitrate);}
    return false;
  }
  if ((cfg_.device_type != 3 && cfg_.device_type != 4) || cfg_.channel > 1 ||
    (cfg_.device_type == 3 && cfg_.channel != 0))
  {
    if (error) {*error = "zlg_device_type은 3(USBCAN-I, CAN0만) 또는 4(USBCAN-II, CAN0·CAN1)";}
    return false;
  }
  if (!load(error)) {
    return false;
  }
  const uint32_t type = cfg_.device_type, index = cfg_.device_index, ch = cfg_.channel;
  if (api_->OpenDevice(type, index, 0) != kStatusOk) {
    if (error) {*error = describe() + ": VCI_OpenDevice 실패 (USB 연결, udev 권한(04cc:1240), 다른 프로그램의 점유 확인)";}
    return false;
  }
  VciInitConfig init{0, 0xFFFFFFFF, 0, 1, t0, t1, 0};  // 모든 ID 수신, 정상 모드
  if (api_->InitCAN(type, index, ch, &init) != kStatusOk || api_->StartCAN(type, index, ch) != kStatusOk) {
    if (error) {*error = describe() + ": VCI_InitCAN/StartCAN 실패 (채널·비트레이트 확인)";}
    api_->CloseDevice(type, index);
    return false;
  }
  open_ = true;
  pending_.clear();
  return true;
}

void ZlgCan::close()
{
  if (!open_) {
    return;
  }
  open_ = false;
  pending_.clear();
  // 마지막 프레임이 어댑터를 떠날 시간을 준 뒤 채널을 내린다 (controlcan.py와 같이 20 ms)
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  api_->ResetCAN(cfg_.device_type, cfg_.device_index, cfg_.channel);
  api_->CloseDevice(cfg_.device_type, cfg_.device_index);
}

bool ZlgCan::send(const std::vector<CanFrame> & frames)
{
  if (!open_) {
    return false;
  }
  if (frames.empty()) {
    return true;
  }
  std::vector<VciCanObj> objs(frames.size());
  for (std::size_t i = 0; i < frames.size(); ++i) {
    auto & o = objs[i];
    std::memset(&o, 0, sizeof(o));
    o.ID = frames[i].id & 0x7FF;
    o.SendType = 1;  // 한 번만 보낸다: 오래된 명령을 어댑터가 재전송하지 않게
    o.DataLen = std::min<uint8_t>(frames[i].len, 8);
    std::memcpy(o.Data, frames[i].data.data(), 8);
  }
  const uint32_t n = api_->Transmit(cfg_.device_type, cfg_.device_index, cfg_.channel,
      objs.data(), static_cast<uint32_t>(objs.size()));
  return n == objs.size();
}

bool ZlgCan::poll_device()
{
  VciCanObj buf[kReceiveBatch];
  const uint32_t n = api_->Receive(cfg_.device_type, cfg_.device_index, cfg_.channel, buf, kReceiveBatch, 0);
  if (n == 0xFFFFFFFFu || n > kReceiveBatch) {
    return false;  // USB 분리 등
  }
  for (uint32_t i = 0; i < n; ++i) {
    if (buf[i].ExternFlag || buf[i].RemoteFlag || buf[i].ID > 0x7FF || buf[i].DataLen > 8) {
      continue;
    }
    CanFrame f;
    f.id = buf[i].ID;
    f.len = buf[i].DataLen;
    std::memcpy(f.data.data(), buf[i].Data, 8);
    pending_.push_back(f);
  }
  return true;
}

bool ZlgCan::receive(CanFrame & frame, int timeout_ms)
{
  if (!open_) {
    return false;
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
  while (true) {
    if (!pending_.empty()) {
      frame = pending_.front();
      pending_.pop_front();
      return true;
    }
    if (!poll_device()) {
      close();
      return false;
    }
    if (!pending_.empty()) {
      continue;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
}

std::unique_ptr<CanBus> make_can_bus(
  const std::string & backend, const std::string & socketcan_interface, const ZlgCanConfig & zlg)
{
  if (backend == "socketcan") {
    return std::make_unique<SocketCan>(socketcan_interface, true);
  }
  if (backend == "zlg") {
    return std::make_unique<ZlgCan>(zlg);
  }
  return nullptr;
}

// ---------------------------------------------------------------- RS485 시리얼

SerialPort::~SerialPort() { close(); }

namespace
{
speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return 0;
  }
}
}  // namespace

bool SerialPort::open(const std::string & path, int baudrate, std::string * error)
{
  close();
  const speed_t speed = to_speed(baudrate);
  if (speed == 0) {
    if (error) {*error = "지원하지 않는 baudrate " + std::to_string(baudrate);}
    return false;
  }
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    if (error) {*error = "시리얼 포트 '" + path + "' 열기 실패: " + std::strerror(errno) +
                       " (udev 규칙, dialout 그룹 확인)";}
    return false;
  }
  termios tio{};
  if (::tcgetattr(fd_, &tio) < 0) {
    if (error) {*error = std::string("tcgetattr 실패: ") + std::strerror(errno);}
    close();
    return false;
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  tio.c_cflag = (tio.c_cflag & ~CSIZE) | CS8;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd_, TCSANOW, &tio) < 0) {
    if (error) {*error = std::string("tcsetattr 실패: ") + std::strerror(errno);}
    close();
    return false;
  }
  // FTDI(U2D2 등)는 기본 16 ms씩 모아 보내 응답이 늦게 온다 → 저지연(1 ms). pty 등 지원하지 않으면 무시
  low_latency_ = false;
  serial_struct ss{};
  if (::ioctl(fd_, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;
    low_latency_ = ::ioctl(fd_, TIOCSSERIAL, &ss) == 0;
  }
  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::write_all(const std::vector<uint8_t> & bytes)
{
  std::size_t off = 0;
  while (off < bytes.size()) {
    const ssize_t n = ::write(fd_, bytes.data() + off, bytes.size() - off);
    if (n > 0) {
      off += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN) {
      return false;
    }
    pollfd p{fd_, POLLOUT, 0};
    if (::poll(&p, 1, 20) <= 0) {
      return false;
    }
  }
  return true;
}

int SerialPort::read_some(uint8_t * buf, std::size_t n, int timeout_ms)
{
  pollfd p{fd_, POLLIN, 0};
  const int r = ::poll(&p, 1, timeout_ms);
  if (r < 0) {
    return errno == EINTR ? 0 : -1;
  }
  if (r == 0) {
    return 0;
  }
  if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    return -1;
  }
  const ssize_t got = ::read(fd_, buf, n);
  if (got < 0) {
    return errno == EAGAIN ? 0 : -1;
  }
  return static_cast<int>(got);
}

void SerialPort::flush_input()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
}

}  // namespace airo_swerve_base
