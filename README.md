# airo_swerve_ros2

AIRO 4륜 독립 조향(swerve) 이동 로봇용 ROS 2 Humble 패키지입니다. 바퀴 4개가 각각 조향되어 앞뒤·옆·대각선 이동과 제자리 회전을 합니다.

| 패키지 | 내용 |
|---|---|
| `airo_swerve_bringup` | 실행 launch, 하드웨어 설정 `config/hardware.yaml`, 라이다 설정 `config/lidar.yaml`, udev 규칙, 상태 모니터 |
| `airo_swerve_description` | URDF, 메시, 치수 `config/geometry.yaml`, RViz 설정 |
| `airo_swerve_control` | swerve 컨트롤러 (`/cmd_vel` → 조향 4 + 바퀴 4, `/odom`) |
| `airo_swerve_base` | 하드웨어 인터페이스 (RMD-X8 조향 CAN, MD400T 구동 RS485), 모터 설정 도구 |
| `airo_swerve_navigation` | SLAM (Cartographer), 자율 주행 (nav2) 설정과 launch |

## 설치

Ubuntu 22.04, ROS 2 Humble

```bash
mkdir -p ~/airo_ws/src && cd ~/airo_ws/src
git clone https://github.com/ingyu0808/airo_swerve_ros2.git
git clone https://github.com/Slamtec/sllidar_ros2.git   # 라이다 드라이버 (rosdep에 없음)
cd ~/airo_ws
rosdep install --from-paths src --ignore-src -y          # Cartographer, nav2, teleop 등
colcon build --symlink-install
source install/setup.bash
```

- rosdep이 안 되면 직접 설치합니다: `sudo apt install ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-teleop-twist-keyboard`
- `--symlink-install` 없이 빌드했다면 yaml·launch·Python 파일을 고친 뒤 `colcon build`를 다시 해야 반영됩니다.

실물 PC는 처음 한 번 장치 권한과 CAN 라이브러리를 설치합니다.

```bash
sudo cp src/airo_swerve_ros2/airo_swerve_bringup/udev/99-airo-swerve.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER                                           # 다시 로그인
sudo install -m 0755 <경로>/libusbcan.so /usr/local/lib/ && sudo ldconfig   # ZLG USB-CAN 라이브러리
ls -l /dev/swerve_rs485 /dev/rplidar                                     # 확인: RS485 변환기, 라이다
```

## 1. 로봇 켜기 (bringup)

```bash
ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true                          # 실물
ros2 launch airo_swerve_bringup bringup.launch.py use_mock_hardware:=true rviz:=true  # 모터 없이 (라이다는 켜짐)

ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 키보드 조종 (Shift+키 = 옆 이동)
```

모터, 컨트롤러, 라이다, odom을 같이 켭니다. 라이다 없이 띄우려면 `lidar:=false`.
터미널에는 상태가 나옵니다.

- 모두 정상이면 초록색 **AIRO READY** 배너
- 문제가 있으면 빨간색 **ERROR** 배너, ✘ 항목, 해결 명령. 20초가 지나도 다 안 뜨거나, 모터가 FAULT이거나, READY 뒤에 라이다·odom이 끊길 때 나옵니다.

```
   ✔ 모터        ENABLED (조향 4 · 구동 4 정상)
   ✔ 컨트롤러    2/2 active
   ✔ 라이다      /scan 10.4 Hz
   ✔ 오도메트리  /odom 50 Hz
```

RViz에는 로봇 모델과 `/scan`(빨간 점)이 보입니다. SLAM·주행 launch는 RViz를 따로 띄우니, 그때는 bringup을 `rviz:=true` 없이 켭니다. RViz가 여러 개면 CPU를 많이 씁니다.

| 토픽 / 서비스 | 타입 | |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z`. 0.5 s 끊기면 정지 |
| `/odom`, TF `odom → base_link` | `nav_msgs/Odometry` | 50 Hz |
| `/joint_states` | `sensor_msgs/JointState` | 조향 4, 바퀴 4 |
| `/scan` | `sensor_msgs/LaserScan` | 라이다, frame `laser_link`, 10 Hz |
| `/map`, TF `map → odom` | `nav_msgs/OccupancyGrid` | SLAM(Cartographer) 또는 저장한 지도 + AMCL |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 모터 상태, 알람 |
| `/swerve_hardware/reset` | `std_srvs/Trigger` | E-stop·통신 끊김(FAULT) 뒤 재개 |

### 라이다

RPLIDAR A2M12 (256000 bps, Sensitivity 모드, 10 Hz)가 차체 윗면 좌우 가운데, 앞쪽 끝판에서 라이다 중심까지 58 mm 안쪽에 달려 있습니다.
라이다의 0° 방향이 로봇 뒤쪽을 보도록 달려 있어서 `lidar_yaw`가 180°입니다.

- 포트·통신 속도·스캔 모드: `airo_swerve_bringup/config/lidar.yaml`
- 장착 위치·방향: `airo_swerve_description/config/geometry.yaml`의 `lidar_*`. 높이 `lidar_z`(0.47 m)는 실측값이 아니니 재서 고치면 좋습니다.

## 2. 지도 만들기 (SLAM)

Cartographer 2D로 지도를 만듭니다. 라이다와 바퀴 odom만 쓰고 IMU는 없습니다. 설정은 `airo_swerve_navigation/config/cartographer_2d.lua`입니다.
지도의 원점 (0, 0)은 SLAM을 시작할 때 로봇이 있던 자리입니다.

```bash
# 터미널 1: 로봇
ros2 launch airo_swerve_bringup bringup.launch.py
# 터미널 2: Cartographer + RViz
ros2 launch airo_swerve_navigation slam.launch.py
# 터미널 3: 키보드로 천천히 돌아다니기
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# 터미널 4: 다 돌았으면 저장
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map   # → ~/maps/my_map.pgm, ~/maps/my_map.yaml
```

- IMU가 없으니 회전은 천천히 합니다. 처음 자리로 한 번 돌아오면 지도의 어긋남이 맞춰집니다.
- `-f`에 상대 경로(`maps/my_map`)를 쓰면 지금 터미널의 폴더에 저장됩니다. 절대 경로(`~/maps/...`)를 쓰세요.
- 저장한 뒤 SLAM(터미널 2)은 Ctrl+C로 끕니다. 주행과 같이 켜 두면 둘 다 `map → odom`을 내서 위치가 튑니다.

## 3. 자율 주행 (nav2)

저장한 지도에서 AMCL로 위치를 잡고, MPPI(Omni) 컨트롤러로 경로를 따라갑니다. 옆으로도 움직이고, 속도는 0.5 m/s, 0.8 rad/s로 제한했습니다.

```bash
# 터미널 1: 로봇
ros2 launch airo_swerve_bringup bringup.launch.py
# 터미널 2: nav2 + RViz
ros2 launch airo_swerve_navigation navigation.launch.py map:=$HOME/maps/my_map.yaml
```

1. **처음 위치 찍기:** RViz 위쪽의 **2D Pose Estimate**를 누르고, 지도에서 로봇이 실제로 있는 곳을 클릭한 채 로봇 앞쪽 방향으로 끕니다.
   찍기 전에는 `Please set the initial pose...` 경고가 나오고 경로 계획 노드가 기다립니다. 정상입니다.
2. 빨간 스캔 점이 지도의 벽과 겹치는지 봅니다. 어긋나면 다시 찍습니다.
3. **목표 주기:** **Nav2 Goal**을 누르고 목표 위치를 클릭한 채 도착 방향으로 끕니다. **로봇이 실제로 움직이니** 비상정지를 손 닿는 곳에 둡니다.
4. 멈추려면 RViz의 Navigation 2 패널에서 **Cancel**을 누릅니다. 급할 때는 E-stop.

`slam:=true`로 실행하면 저장한 지도 없이 Cartographer로 지도를 만들면서 주행합니다. 이때는 처음 위치를 찍지 않아도 됩니다.

## 문제 해결

| 증상 | 원인 · 해결 |
|---|---|
| 빨간 ERROR, `모터 ... FAULT` | 통신 끊김, E-stop, 모터 알람. 원인을 해결한 뒤 `ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger` |
| `FAULT: 응답 없음`이 자주 남 | `journalctl -k`에 `usb ... error -71`이 있으면 USB 허브 문제입니다. USB-CAN을 PC 포트에 직접 꽂습니다. CPU가 바쁠 때도 생길 수 있으니 RViz는 하나만 띄웁니다 |
| `라이다 /scan 없음`, 라이다가 안 돎 | `ls -l /dev/rplidar`로 포트를 확인합니다 (udev 규칙). `/dev/ttyUSB0`은 보통 RS485 변환기라서 라이다 포트로 쓰면 안 됩니다 |
| nav2: `Failed to load map yaml file` | `map:=` 경로에 yaml이 없습니다. `ls ~/maps`로 저장한 위치를 확인합니다 |
| nav2: `Configuring ...`에서 더 진행되지 않고 `failed to send response ... (timeout)` | 켠 직후 부하가 높을 때 ROS 통신 응답이 유실된 것입니다. Ctrl+C 후 다시 실행합니다 |
| nav2: `Timed out waiting for transform ... map` | 처음 위치를 아직 안 찍었습니다. 2D Pose Estimate |
| RViz `GLSL link result`, `Message Filter dropping message`, 끌 때 `exit code -6` | 동작에는 영향이 없습니다 |
| `apt`: `Could not get lock` | Ubuntu 자동 업데이트가 apt를 쓰는 중입니다. 기다리거나 `sudo systemctl stop apt-daily.service` |

## 주의

- **전원을 끄기 전에 조향을 0° 근처로 돌려 두세요.** 조향 범위가 ±360°인데, RMD는 켤 때 ±180° 안으로만 각도를 읽어서 감긴 채 끄면 케이블이 더 감길 수 있습니다.
- E-stop을 누르면 FAULT가 되고, 풀어도 스스로 움직이지 않습니다. `ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger`로 재개합니다.

## 모터 설정

모터를 바꾸거나 새로 조립했을 때만, bringup을 끈 상태에서 씁니다. 모듈별 ID·방향·영점은 `hardware.yaml`에 있습니다.

```bash
ros2 run airo_swerve_base rmd_setup scan        # 조향 모터 찾기
ros2 run airo_swerve_base rmd_setup calibrate --config <hardware.yaml> --write   # 바퀴를 앞으로 맞춘 뒤 조향 영점 저장
ros2 run airo_swerve_base md_setup scan         # 구동 드라이버 찾기
ros2 run airo_swerve_base md_setup spin 1 1 5   # 바퀴 방향 확인 (바퀴를 띄우고)
```

## 라이선스

Apache-2.0
