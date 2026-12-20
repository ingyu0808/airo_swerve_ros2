# AIRO Swerve ROS 2

AIRO 4륜 독립 조향(swerve) 이동 로봇의 ROS 2 Humble 패키지입니다.
바퀴 4개가 각각 조향되어 앞뒤·옆·대각선 이동과 제자리 회전을 합니다.

## 한눈에 보기

```
 1. 로봇 켜기  ──▶  2. 지도 만들기  ──▶  지도 저장  ──▶  3. 자율 주행
   (bringup)         (Cartographer)       (~/maps)          (nav2)
```

```bash
ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true                         # 로봇 켜기
ros2 run teleop_twist_keyboard teleop_twist_keyboard                                  # 키보드 조종
ros2 launch airo_swerve_navigation slam.launch.py                                     # 지도 만들기
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map                               # 지도 저장
ros2 launch airo_swerve_navigation navigation.launch.py map:=$HOME/maps/my_map.yaml  # 자율 주행
ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger                         # FAULT 뒤 재개
```

> [!WARNING]
> - **로봇이 실제로 움직입니다.** 비상정지(E-stop)를 손 닿는 곳에 두세요. E-stop을 풀어도 스스로 움직이지 않으니, 위의 reset 명령으로 재개합니다.
> - **전원을 끄기 전에 조향을 0° 근처로 돌려 두세요.** 조향 범위가 ±360°인데 RMD는 켤 때 ±180° 안으로만 각도를 읽어서, 감긴 채 끄면 케이블이 더 감길 수 있습니다.

<details>
<summary><b>처음 설치 (새 PC에서 한 번)</b></summary>

Ubuntu 22.04, ROS 2 Humble

```bash
mkdir -p ~/airo_ws/src && cd ~/airo_ws/src
git clone https://github.com/ingyu0808/airo_swerve_ros2.git
git clone https://github.com/Slamtec/sllidar_ros2.git   # 라이다 드라이버 (rosdep에 없음)
cd ~/airo_ws
rosdep install --from-paths src --ignore-src -y          # Cartographer, nav2, teleop 등
colcon build --symlink-install
source install/setup.bash                                # 새 터미널마다
```

장치 권한과 CAN 라이브러리 (실물 로봇 PC):

```bash
sudo cp src/airo_swerve_ros2/airo_swerve_bringup/udev/99-airo-swerve.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER                                           # 다시 로그인
sudo install -m 0755 <경로>/libusbcan.so /usr/local/lib/ && sudo ldconfig   # ZLG USB-CAN 라이브러리
ls -l /dev/swerve_rs485 /dev/rplidar                                     # 확인: RS485 변환기, 라이다
```

- rosdep이 안 되면: `sudo apt install ros-humble-cartographer-ros ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-teleop-twist-keyboard`
- `--symlink-install` 없이 빌드했다면 yaml·launch·Python 파일을 고친 뒤 `colcon build`를 다시 해야 반영됩니다.

</details>

## 1. 로봇 켜기

```bash
ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true                          # 실물
ros2 launch airo_swerve_bringup bringup.launch.py use_mock_hardware:=true rviz:=true  # 모터 없이 시험
```

모터·컨트롤러·라이다·odom을 같이 켜고, 터미널에 상태를 보여 줍니다. 아래처럼 **AIRO READY**가 뜨면 준비 완료입니다.

<img src="docs/images/bringup_ready.png" alt="정상 부팅: AIRO READY" width="640">

- 조종: `ros2 run teleop_twist_keyboard teleop_twist_keyboard` (Shift+키 = 옆 이동)
- 문제가 있으면 빨간 **ERROR**가 뜹니다 → [문제 해결](#문제-해결)
- 라이다 없이 켜려면 `lidar:=false`

> [!TIP]
> 지도 만들기·자율 주행은 RViz를 따로 띄웁니다. 그때는 bringup을 `rviz:=true` 없이 켜세요. RViz가 여러 개면 CPU를 많이 씁니다.

## 2. 지도 만들기 (SLAM)

| 터미널 | 명령 | |
|---|---|---|
| 1 | `ros2 launch airo_swerve_bringup bringup.launch.py` | 로봇 |
| 2 | `ros2 launch airo_swerve_navigation slam.launch.py` | Cartographer + RViz |
| 3 | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | 키보드 조종 |

1. 키보드로 천천히 돌아다닙니다. IMU가 없으니 **회전은 특히 천천히** 합니다.
2. 처음 자리로 한 번 돌아오면 지도의 어긋남이 맞춰집니다.
3. 지도를 저장합니다.
   ```bash
   mkdir -p ~/maps
   ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map   # → my_map.pgm + my_map.yaml
   ```
4. 터미널 2(SLAM)를 Ctrl+C로 끕니다. 자율 주행과 같이 켜 두면 위치가 튑니다.

> [!NOTE]
> `-f`에는 절대 경로(`~/maps/...`)를 씁니다. `maps/my_map`처럼 쓰면 터미널의 현재 폴더에 저장됩니다.
> 지도 원점 (0, 0)은 SLAM을 시작할 때 로봇이 있던 자리입니다.

## 3. 자율 주행 (nav2)

| 터미널 | 명령 | |
|---|---|---|
| 1 | `ros2 launch airo_swerve_bringup bringup.launch.py` | 로봇 |
| 2 | `ros2 launch airo_swerve_navigation navigation.launch.py map:=$HOME/maps/my_map.yaml` | nav2 + RViz |

RViz에서:

1. **2D Pose Estimate**: 로봇이 실제로 있는 곳을 클릭한 채 로봇 앞쪽 방향으로 끕니다.
   빨간 스캔 점이 지도의 벽과 겹치면 됩니다. 어긋나면 다시 찍습니다.
2. **Nav2 Goal**: 목표를 클릭한 채 도착 방향으로 끕니다. 로봇이 경로를 따라 움직입니다 (옆 이동 포함, 최대 0.5 m/s · 0.8 rad/s).
3. **멈추기**: Navigation 2 패널의 **Cancel**. 급할 때는 E-stop.

처음 위치를 찍기 전에는 `Please set the initial pose...` 경고가 계속 나옵니다. 정상입니다.
`slam:=true`를 붙이면 저장한 지도 없이 지도를 만들면서 주행합니다 (처음 위치 찍기 불필요).

## 문제 해결

빨간 **ERROR**가 뜨면 ✘ 항목이 원인이고, 노란 → 줄이 해결 방법입니다.

<img src="docs/images/bringup_error.png" alt="문제 발생: ERROR (조향 모터 응답 없음 예시)" width="640">

| 증상 | 해결 |
|---|---|
| `모터 FAULT` | 통신 끊김·E-stop·모터 알람. 원인을 해결한 뒤 `ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger` |
| `FAULT: 응답 없음`이 자주 남 | `journalctl -k`에 `usb ... error -71`이 있으면 USB 허브 문제 → USB-CAN을 PC 포트에 직접 꽂기. CPU가 바쁠 때도 생기니 RViz는 하나만 |
| `라이다 /scan 없음` | `ls -l /dev/rplidar`로 포트 확인 (udev 규칙). `/dev/ttyUSB0`은 보통 RS485 변환기라 라이다 포트가 아님 |
| nav2 `Failed to load map yaml file` | `map:=` 경로에 지도가 없음. `ls ~/maps`로 확인 |
| nav2가 `Configuring ...`에서 멈춤, `failed to send response ... (timeout)` | 켠 직후 부하가 높을 때 ROS 통신 응답이 유실된 것. Ctrl+C 후 다시 실행 |
| nav2 `Timed out waiting for transform ... map` | 처음 위치를 아직 안 찍음 → 2D Pose Estimate |
| RViz `GLSL link result`, `Message Filter dropping message`, 끌 때 `exit code -6` | 동작에 영향 없음. 무시 |
| `apt` `Could not get lock` | Ubuntu 자동 업데이트 중. 기다리거나 `sudo systemctl stop apt-daily.service` |

## 참고

<details>
<summary><b>패키지 구성</b></summary>

| 패키지 | 내용 |
|---|---|
| `airo_swerve_bringup` | 실행 launch, 하드웨어 설정 `config/hardware.yaml`, 라이다 설정 `config/lidar.yaml`, udev 규칙, 상태 모니터 |
| `airo_swerve_description` | URDF, 메시, 치수 `config/geometry.yaml`, RViz 설정 |
| `airo_swerve_control` | swerve 컨트롤러 (`/cmd_vel` → 조향 4 + 바퀴 4, `/odom`) |
| `airo_swerve_base` | 하드웨어 인터페이스 (RMD-X8 조향 CAN, MD400T 구동 RS485), 모터 설정 도구 |
| `airo_swerve_navigation` | SLAM (Cartographer `config/cartographer_2d.lua`), 자율 주행 (nav2 `config/nav2.yaml`) |

</details>

<details>
<summary><b>토픽 · 서비스</b></summary>

| 토픽 / 서비스 | 타입 | |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z`. 0.5 s 끊기면 정지 |
| `/odom`, TF `odom → base_link` | `nav_msgs/Odometry` | 50 Hz |
| `/joint_states` | `sensor_msgs/JointState` | 조향 4, 바퀴 4 |
| `/scan` | `sensor_msgs/LaserScan` | 라이다, frame `laser_link`, 10 Hz |
| `/map`, TF `map → odom` | `nav_msgs/OccupancyGrid` | SLAM(Cartographer) 또는 저장한 지도 + AMCL |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 모터 상태, 알람 |
| `/swerve_hardware/reset` | `std_srvs/Trigger` | E-stop·통신 끊김(FAULT) 뒤 재개 |

</details>

<details>
<summary><b>라이다 (RPLIDAR A2M12)</b></summary>

- 256000 bps, Sensitivity 모드, 10 Hz
- 차체 윗면 좌우 가운데, 앞쪽 끝판에서 라이다 중심까지 58 mm 안쪽. 0° 방향이 로봇 뒤쪽을 보도록 달려 있어서 `lidar_yaw`가 180°
- 포트·통신 속도·스캔 모드: `airo_swerve_bringup/config/lidar.yaml`
- 장착 위치·방향: `airo_swerve_description/config/geometry.yaml`의 `lidar_*`. 높이 `lidar_z`(0.47 m)는 실측값이 아니니 재서 고치면 좋습니다

</details>

<details>
<summary><b>모터 설정 도구 (모터를 바꾸거나 새로 조립했을 때만)</b></summary>

bringup을 끈 상태에서 씁니다. 모듈별 ID·방향·영점은 `hardware.yaml`에 있습니다.

```bash
ros2 run airo_swerve_base rmd_setup scan        # 조향 모터 찾기
ros2 run airo_swerve_base rmd_setup calibrate --config <hardware.yaml> --write   # 바퀴를 앞으로 맞춘 뒤 조향 영점 저장
ros2 run airo_swerve_base md_setup scan         # 구동 드라이버 찾기
ros2 run airo_swerve_base md_setup spin 1 1 5   # 바퀴 방향 확인 (바퀴를 띄우고)
```

</details>

## 라이선스

Apache-2.0
