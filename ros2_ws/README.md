# 화재 대피 유도 로봇 — ROS 2

이 작업 공간의 `evacuation_robot`은 프로젝트에서 직접 관리하는 패키지다. Nav2는 지도 기반 위치 추정·경로 계획·주행을 담당하고, `slam_toolbox`는 시뮬레이션 지도 작성에 사용한다. Cartographer는 필수가 아니며 나중에 대체할 수 있다.

현재는 초기 구현이다. Ubuntu 24.04 WSL, ROS 2 Jazzy와 Gazebo Harmonic에서 센서·지도 생성 및 Nav2 연동을 시험했다. 시뮬레이션 로봇과 공간은 임의의 모델이며 실물 로봇의 크기와 다르다.

## 설치와 빌드

ROS 2 Jazzy를 설치하고 해당 환경을 source한 Ubuntu 24.04에서 아래 명령을 실행한다. `rosdep`이 설정되어 있어야 한다.

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## 지도 작성

각 터미널에서 ROS와 이 작업 공간을 source한다. 첫 번째 터미널에서 가상 환경을 실행한다.

```bash
ros2 launch evacuation_robot simulation.launch.py
```

두 번째 터미널에서 SLAM을 실행한다.

```bash
ros2 launch evacuation_robot mapping.launch.py
```

로봇을 별도 텔레오퍼레이션 도구로 `/cmd_vel`에 `geometry_msgs/msg/Twist`를 발행하여 움직이고, 지도를 완성한 후 저장한다. 예를 들어 `teleop_twist_keyboard`를 사용한다면 `ros2 run teleop_twist_keyboard teleop_twist_keyboard`를 실행한다. 저장할 디렉터리는 미리 만들어 둔다.

```bash
ros2 run nav2_map_server map_saver_cli -f "$HOME/evacuation_map" --ros-args -p save_map_timeout:=15.0
```

## 순찰 및 대피

지도 작성 노드를 종료한 뒤 시뮬레이션은 실행한 상태로 둔다. SLAM과 AMCL이 동시에 `map → odom`을 발행하지 않도록 한다. 새 터미널에서 Nav2와 임무 노드를 실행한다.

```bash
ros2 launch evacuation_robot navigation.launch.py map:=$HOME/evacuation_map.yaml use_sim_time:=true
```

별도 터미널에서 `ros2 run rviz2 rviz2`로 RViz를 실행하고 Map과 RobotModel을 추가한 뒤, 고정 프레임을 `map`으로 설정하고 **2D Pose Estimate**로 AMCL의 초기 위치를 지정한다. 임무 노드는 경보를 기다리며, 경보가 들어오고 Nav2와 AMCL이 준비되면 순찰한다. 시뮬레이션에서는 다음 명령으로 경보를 입력한다.

```bash
ros2 topic pub --once /evacuation/alarm std_msgs/msg/Bool '{data: true}'
```

다른 위치 추정기를 쓸 때만 `mission.yaml`의 `require_amcl_pose`를 변경한다. 다음 명령은 버튼 입력을 모의하여 진행 중인 순찰 목표를 취소하고 출구 목표로 전환한다.

```bash
ros2 topic pub --once /evacuation/request std_msgs/msg/Bool '{data: true}'
```

도착하면 5초 후 순찰로 돌아간다. 이동 실패나 목표 거부 시 자동으로 다시 주행하지 않고 `navigation_failed` 상태로 정지한다. 재시작 전에 원인을 확인해야 한다. 상태는 `/evacuation/state`, 조명 명령은 `/evacuation/light`에서 확인한다. 조명 값은 기존 코드의 1(빨강), 2(파랑), 3(파랑 점멸)을 따른다. 조명 메시지를 실제 장치에 연결하는 ROS 2 드라이버는 아직 없다.

마이크와 Raspberry Pi 버튼을 연결할 때는 실행 명령에 `enable_microphone:=true enable_gpio:=true`를 추가한다. 마이크는 ALSA `arecord`로 입력받고, 설정된 음량 이상이 일정 시간 지속되면 경보를 발행한다. **경보음의 종류를 분류하는 기능은 아니므로** 다른 큰 소리에도 반응할 수 있다. 마이크 장치, 음량 임계값, 지속 시간과 GPIO 핀은 `config/mission.yaml`에서 설정한다. 실제 환경에 맞춘 조정과 검증이 필요하다. `enable_gpio`에는 해당 Raspberry Pi와 호환되는 `RPi.GPIO`가 필요하다.

안내 음성은 `aplay`와 기존 녹음 파일을 사용한다. 순찰 및 출구 이동 중에는 안내를 반복하고 도착하면 도착 음성을 재생한다. 소리 출력을 사용하지 않으려면 `enable_voice:=false`를 지정한다. `arecord`와 `aplay`는 Ubuntu의 `alsa-utils` 패키지에서 제공된다.

기본 좌표는 기존 코드의 예시이므로 새 지도에 맞게 `src/evacuation_robot/config/mission.yaml`을 수정해야 한다. Navigation launch는 `src/evacuation_robot/config/nav2.yaml`을 사용한다. 이 설정은 시뮬레이션을 위한 초기 설정이며 실제 로봇 크기·속도·센서에 맞는 별도 검증과 조정이 필요하다. 실물 로봇에 그대로 적용하지 않는다.

## 통합 시험

`bash tools/smoke_simulation.sh`, `bash tools/smoke_mapping.sh`, `bash tools/smoke_navigation.sh`는 각각 센서 메시지, 지도 생성, 지도 저장 후 순찰 및 대피 목표 전환을 확인한다. 내비게이션 시험은 두 순찰 목표의 성공, 대피 목표 성공, 순찰 재개를 확인한다. 독립된 ROS 도메인과 Gazebo 파티션을 사용하며 시험 중 별도의 시뮬레이터가 열린다. 시험 성공은 장시간 순찰이나 다른 환경에서의 동작을 보장하지 않는다.
