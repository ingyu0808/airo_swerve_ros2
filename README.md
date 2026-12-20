# airo_swerve_ros2

AIRO 4륜 독립 조향(swerve) 이동 로봇용 ROS 2 Humble 패키지입니다.

| 패키지 | 내용 |
|---|---|
| `airo_swerve_bringup` | 실행 launch, 하드웨어 설정 `config/hardware.yaml`, udev 규칙 |
| `airo_swerve_description` | URDF, 메시, RViz 설정 |
| `airo_swerve_control` | swerve 컨트롤러 (`/cmd_vel` → 조향 4 + 바퀴 4, `/odom`) |
| `airo_swerve_base` | 하드웨어 인터페이스 (RMD-X8 조향 CAN, MD400T 구동 RS485), 모터 설정 도구 |
| `airo_swerve_navigation` | SLAM (slam_toolbox), 자율 주행 (nav2) 설정과 launch |

## 설치

Ubuntu 22.04, ROS 2 Humble

```bash
mkdir -p ~/airo_ws/src && cd ~/airo_ws/src
git clone https://github.com/ingyu0808/airo_swerve_ros2.git
cd ~/airo_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

실물 PC는 처음 한 번 장치 권한과 CAN 라이브러리를 설치합니다.

```bash
sudo cp src/airo_swerve_ros2/airo_swerve_bringup/udev/99-airo-swerve.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo usermod -aG dialout $USER                                           # 다시 로그인
sudo install -m 0755 <경로>/libusbcan.so /usr/local/lib/ && sudo ldconfig   # ZLG USB-CAN 라이브러리
```

## 실행

```bash
ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true                          # 실물
ros2 launch airo_swerve_bringup bringup.launch.py use_mock_hardware:=true rviz:=true  # 하드웨어 없이

ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 키보드 조종 (Shift+키 = 옆 이동)
```

| 토픽 / 서비스 | 타입 | |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `linear.y`, `angular.z`. 0.5 s 끊기면 정지 |
| `/odom`, TF `odom → base_link` | `nav_msgs/Odometry` | 50 Hz |
| `/joint_states` | `sensor_msgs/JointState` | 조향 4, 바퀴 4 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 모터 상태, 알람 |
| `/swerve_hardware/reset` | `std_srvs/Trigger` | E-stop·통신 끊김(FAULT) 뒤 재개 |

## SLAM, 자율 주행

라이다(RPLIDAR)를 차체 위 가운데에 달고, bringup을 `lidar:=true`로 띄웁니다.
라이다 모델에 맞는 통신 속도는 `airo_swerve_bringup/config/lidar.yaml`, 장착 위치는 `airo_swerve_description/config/geometry.yaml`의 `lidar_*`입니다.

```bash
ros2 launch airo_swerve_bringup bringup.launch.py lidar:=true

# 1) 지도 만들기: 키보드로 천천히 한 바퀴 돌고 저장
ros2 launch airo_swerve_navigation slam.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# 2) 저장한 지도로 자율 주행: RViz에서 2D Pose Estimate로 처음 위치, Nav2 Goal로 목표
ros2 launch airo_swerve_navigation navigation.launch.py map:=$HOME/maps/my_map.yaml
```

`navigation.launch.py slam:=true`는 지도를 만들면서 바로 주행합니다. 경로 추종은 MPPI(Omni)라 옆으로도 움직이고, 속도는 0.5 m/s, 0.8 rad/s로 제한했습니다.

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
