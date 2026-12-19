# airo_swerve_ros2

AIRO 4륜 독립 조향(swerve) 이동 로봇용 ROS 2 Humble 패키지입니다.
`bringup` 하나로 실물 로봇을 띄우고, `/cmd_vel`로 전후·좌우·회전을 동시에(holonomic) 명령합니다.

| 패키지 | 내용 |
|---|---|
| `airo_swerve_description` | URDF(xacro), 메시, 치수(`config/geometry.yaml`), RViz 설정, URDF 확인용 `display.launch.py` |
| `airo_swerve_control` | swerve 기구학과 ros2_control 컨트롤러 `airo_swerve_control/SwerveDriveController` |
| `airo_swerve_base` | 실물 하드웨어 인터페이스(RMD-X8 조향 CAN + MD400T 구동 RS485), 모터 설정 도구 `rmd_setup`, `md_setup` |
| `airo_swerve_bringup` | `bringup.launch.py`, 실물 설정(`config/hardware.yaml`), udev 규칙 |

```
/cmd_vel ─▶ swerve_drive_controller ─▶ 조향각 4개(position) + 바퀴 속도 4개(velocity)
                 │  ▲                         │
                 ▼  └── 조향각·바퀴 위치 ◀────┤  SwerveSystemHardware ─┬─ CAN 1 Mbps ─ RMD-X8 ×4 (조향)
          /odom, odom→base_link TF            │                        └─ RS485 19200 bps ─ MD400T ×2 ─ MDH250 ×4 (구동)
                                              └─ use_mock_hardware:=true → mock_components (하드웨어 없이)
```

## 하드웨어

| 항목 | 장치 | 연결 |
|---|---|---|
| 조향 4개 | MyActuator RMD-X8 (ID 1~4) | MYACTUATOR USB-CAN (ZLG USBCAN-I 호환), 1 Mbps |
| 구동 4개 | MDH250 인휠 모터 | MD400T 2대 (ID 1 = 뒤, ID 2 = 앞), U2D2(FTDI) RS-485, 19200 bps |
| 치수 | 휠베이스 0.586 m, 트랙 0.496 m, 바퀴 반지름 0.103 m | |

모듈과 장치 짝(ID, 채널, 방향 부호, 조향 영점)은 `airo_swerve_bringup/config/hardware.yaml` 한 곳에 있습니다.

## 설치

Ubuntu 22.04 + ROS 2 Humble 기준입니다.

```bash
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-joint-state-publisher-gui ros-humble-teleop-twist-keyboard libusb-1.0-0

mkdir -p ~/airo_ws/src && cd ~/airo_ws/src
git clone <이 저장소 주소> airo_swerve_ros2
cd ~/airo_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

### 실물 PC 준비 (한 번만)

```bash
# 1) USB 장치 이름·권한: U2D2 → /dev/swerve_rs485, ZLG USB-CAN 권한, FTDI 지연 1 ms
sudo cp src/airo_swerve_ros2/airo_swerve_bringup/udev/99-airo-swerve.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER        # 다시 로그인해야 적용

# 2) ZLG USBCAN 리눅스 라이브러리 (ZLG/MYACTUATOR에서 받은 64비트 libusbcan.so)
sudo install -m 0755 /경로/libusbcan.so /usr/local/lib/libusbcan.so && sudo ldconfig
```

ZLG 라이브러리를 구할 수 없으면, SocketCAN 어댑터(candleLight 등)를 쓰고 `hardware.yaml`에서 `can_backend: socketcan`으로 바꾸면 됩니다.

## 실행

```bash
ros2 launch airo_swerve_bringup bringup.launch.py                    # 실물
ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true         # 실물 + RViz
ros2 launch airo_swerve_bringup bringup.launch.py use_mock_hardware:=true rviz:=true   # 하드웨어 없이

ros2 run teleop_twist_keyboard teleop_twist_keyboard                 # 다른 터미널에서 키보드 조종 (Shift+키 = 옆 이동)
ros2 launch airo_swerve_description display.launch.py                # URDF만 확인 (슬라이더로 관절 움직이기)
```

| launch 인자 | 기본값 | 내용 |
|---|---|---|
| `rviz` | `false` | RViz 실행 |
| `use_mock_hardware` | `false` | 실물 대신 ros2_control mock 하드웨어 |
| `hardware_config` | `airo_swerve_bringup/config/hardware.yaml` | 모터 ID·방향·영점·포트 |
| `controllers_file` | `airo_swerve_control/config/swerve_controllers.yaml` | 컨트롤러 설정 |

## ROS 인터페이스

| 이름 | 타입 | 내용 |
|---|---|---|
| `/cmd_vel` (구독) | `geometry_msgs/Twist` | `linear.x`, `linear.y` [m/s], `angular.z` [rad/s]. 0.5 s 동안 안 오면 정지 |
| `/odom` | `nav_msgs/Odometry` | 바퀴 엔코더 + 조향각 오도메트리, 50 Hz |
| TF `odom → base_link` | | `enable_odom_tf: false`로 끌 수 있음 (EKF를 쓸 때) |
| `/joint_states` | `sensor_msgs/JointState` | 조향 4개, 바퀴 4개 (100 Hz) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 하드웨어 상태, 모터별 각도·온도·전압·rpm·알람 (실물) |
| `/swerve_hardware/reset` | `std_srvs/Trigger` | FAULT 해제 후 재개 (실물) |

`base_link`는 조향축 4개의 중심을 지면에 내린 점이고, 로봇 앞이 +x입니다.

## 상태와 E-stop 복구

| 상태 | 뜻 | 바퀴 |
|---|---|---|
| `WAITING` | 시작 직후, 모든 모터 응답과 시작 점검 대기 (`startup_timeout_ms`) | 0 rpm |
| `ENABLED` | 모든 모터 응답, 알람 없음 | 명령 전달 |
| `FAULT` | 응답 끊김(`comm_timeout_ms`) 또는 알람. E-stop을 누르면 드라이버 전원이 끊겨 여기로 옴 | 0 rpm, 조향 명령 중단 |

FAULT 뒤에는 원인이 사라져도 스스로 다시 움직이지 않습니다. E-stop을 풀고 아래 명령으로 재개합니다(`auto_recover: true`면 1초 정상 후 자동 재개).

```bash
ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger
```

## 전원 끄기 전

조향 범위는 ±360°입니다(슬립링이 없어 케이블 감김 한계). RMD는 전원을 켜면 다회전 각도를 잊고 −180°~+180°로 시작합니다. 조향이 +300°에 감긴 채로 끄면 다시 켰을 때 −60°로 읽혀서, 케이블이 한 바퀴 더 감긴 상태로 범위를 다시 쓰게 됩니다.
**끄기 전에 조향을 0° 근처로 돌려 두세요.** 정지 상태에서 `/joint_states`의 조향각이 ±180° 안인지 확인하면 됩니다.

## 조향 동작

컨트롤러(`airo_swerve_control`)는 역기구학 결과에 다음 처리를 더합니다.

1. **명령 제한**: 병진 0.8 m/s, 회전 1.2 rad/s, 가속 1.0 m/s², 2.0 rad/s².
2. **각도 최적화**: 목표각 θ + kπ 후보 중 범위 안에서 지금 각도에 가장 가까운 것을 고르고, 홀수 k면 바퀴를 역회전합니다.
3. **저속 조향 유지**: `steering_hold_speed`(0.05 m/s)보다 느린 바퀴는 조향을 붙잡고 투영 속도만 냅니다. 회전 중심이 바퀴 옆을 지날 때 조향이 반 바퀴 도는 것을 막습니다.
4. **되감기 줄이기**: 회전하면서 이동하면 바퀴 방향이 한쪽으로 계속 감깁니다. 바퀴가 `unwind_speed`(0.10 m/s)보다 느린 순간 미리 가운데 쪽으로 되감고(`unwind_speed`), 한계에 닿으면 0° 근처까지 한 번에 돌아옵니다(`unwind_to_center`).
5. **포화 처리, 동기 감속, 코사인 스케일링**: 바퀴 최대 속도(200 rpm)를 넘거나 조향이 덜 돌았으면 차체 전체 속도를 같은 비율로 줄여, 바퀴가 옆으로 끌리지 않게 합니다.

순기구학(오도메트리)은 네 모듈의 바퀴 이동량·조향각에 대한 최소제곱해입니다.

## 처음 설정

모터를 바꾸거나 새로 조립했을 때만 합니다. 설정 도구는 **bringup을 끈 상태**에서 씁니다.

```bash
ros2 run airo_swerve_base rmd_setup scan                 # RMD ID·모델·전압·오류
ros2 run airo_swerve_base rmd_setup read --watch         # 조향 각도
ros2 run airo_swerve_base rmd_setup accel [값]           # 조향 가감속 읽기/쓰기 (지금 30000 °/s², ROM 저장)
ros2 run airo_swerve_base rmd_setup calibrate --config <src>/airo_swerve_bringup/config/hardware.yaml --write
                                                          # 바퀴 4개를 +x로 정렬한 뒤 조향 영점 저장
ros2 run airo_swerve_base md_setup scan                  # MD400T ID·통신 속도 찾기
ros2 run airo_swerve_base md_setup check                 # 모델명·설정 점검 (bringup과 같은 기준)
ros2 run airo_swerve_base md_setup spin 1 1 5            # ID1 MOT1 5 rpm 2초 (바퀴 띄우고 방향 확인)
```

순서:
1. **장치 확인**: `rmd_setup scan`으로 RMD 1~4, `md_setup scan`으로 MD400T ID 1, 2(19200 bps)가 응답하는지 봅니다.
2. **방향 부호**: 바퀴를 띄우고 `md_setup spin`, `rmd_setup jog --relative`로 하나씩 돌려 `hardware.yaml`의 `wheel_direction`, `steering_direction`을 맞춥니다. 바퀴 +회전이 전진, 조향 +각도가 위에서 봐서 반시계 방향입니다.
3. **조향 영점**: `rmd_setup calibrate --write`.
4. **확인**: bringup 후 앞(`i`), 옆(`Shift+J/L`), 회전(`j/l`)이 맞는지 봅니다.

각 도구의 `-h`에서 하위 명령 전체를 볼 수 있습니다.

## 주요 파라미터

컨트롤러(`airo_swerve_control/config/swerve_controllers.yaml`):

| 파라미터 | 값 | 비고 |
|---|---|---|
| `module_x`, `module_y` | ±0.293, ±0.247955 m | `geometry.yaml`과 같아야 함 (테스트가 확인) |
| `wheel_radius` | 0.103 m | 실측 확인 |
| `steering_min` / `steering_max` | ±6.283 rad | ±360° |
| `max_steering_rate` | 12.566 rad/s | 720°/s |
| `linear.max_velocity` / `max_acceleration` | 0.8 m/s / 1.0 m/s² | |
| `angular.max_velocity` / `max_acceleration` | 1.2 rad/s / 2.0 rad/s² | |
| `cmd_vel_timeout` | 0.5 s | |

실물(`airo_swerve_bringup/config/hardware.yaml`)은 각 줄에 설명이 있습니다. 바퀴 피드백은 `md_feedback_mode: reply`로 약 19 Hz(19200 bps 한계)이고, 그 사이 위치는 엔코더 속도로 이어 붙여 odom이 100 Hz로 매끄럽게 나옵니다.

## 테스트

```bash
colcon test --packages-select airo_swerve_description airo_swerve_control airo_swerve_base airo_swerve_bringup
colcon test-result --verbose
```

기구학·컨트롤러(gtest), 모터 패킷 바이트, URDF 전개, 설정 파일 사이 일관성을 확인합니다.

## 라이선스

Apache-2.0
