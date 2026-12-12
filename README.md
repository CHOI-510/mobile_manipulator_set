# Mobile Manipulator Set

Ridgeback + UR10e + Robotiq 2F-140 + RealSense D455의 공통 시뮬레이션 패키지입니다. Gazebo에서 Ridgeback 한 대가 작업대 앞에 직선 주차한 뒤 MoveIt 2 궤적으로 부품을 들어 올립니다. MuJoCo는 기록된 주차 자세에서 같은 팔·그리퍼 명령을 재생합니다.

## 팔 전방 장착 · 2026-12-12

UR10e 장착점(`mid_mount_joint`)을 차체 중심에서 앞으로 0.25 m 옮겼습니다(`xyz="0.25 0 0.06"`, 회전 없음). 협동3 Isaac 장면 `environment_setting_robot1_nav_05_front_arm.usd`(PR #29)와 같은 값입니다. 주차 위치(월드 원점)는 그대로 두고 작업대·부품·트레이 위치·카메라 관측 자세를 `model.ARM_FORWARD`만큼 앞으로 옮겨서, 팔 기준 배치는 이전과 같습니다. Nav2 맵의 작업대 영역은 `TABLE_CENTER`에서 자동으로 따라옵니다.

`reference/`의 `trajectory.json`·`gazebo.json`·`mujoco.json`은 **전방 장착 기준으로 다시 기록한 것**입니다(2026-12-12). Gazebo에서 0.59 m 주행·주차 후 유지 1.14초 동안 최소 139.1 mm 들어 올렸고 주차 후 베이스 이동은 0.06 mm였습니다. 같은 파일(`trajectory_sha256` `37a2fb93…`)을 MuJoCo로 재생해 5/5회 성공, 최소 상승 138.2 mm였습니다. 두 엔진 모두 유지 구간에서 양쪽 패드 접촉을 확인했습니다. 아래 「검증 결과 · 2026-12-11」과 `reference/testbed_validation.json`(Nav2·Pick/Place 시나리오)은 아직 중앙 장착 기준입니다.

## 실행 범위

| 단계 | 테스트베드 |
| --- | --- |
| 1. Gazebo·주행 | 기존 직선 주차, D455, 팔 없는 메카넘 주행과 odom·TF 측정, Nav2 접근과 정밀 주차 |
| 2. MoveIt 2 | 기존 파지·상승 기록, 주차 위치에서 PICK·PLACE, 물체 부착·분리, 지정 위치 배치 |
| 3. MuJoCo | 동일 궤적의 ROS 없는 재생과 Gazebo 결과 비교 |
| 4. Isaac Sim | 팀 USD를 받는 Isaac Sim 5.1 ROS 2 브리지 예제 |
| 5. 강화학습 | Gymnasium 닫기 타이밍 환경과 동일 시드 기준·보정 정책 평가 |
| 6. 관제 | 기존 `MoveTo`, `PickPlace`, `Detect`, 테스트베드 진행 상태·실패 진단 |
| 7. 통합 | 주차 → 인식 → 집기 → 배치, 오류 주입, 분리된 Gazebo 세션 반복 시험 |

`assets/`에는 통합 URDF·메쉬와 D455 원본 USD·재질이 있습니다. Gazebo는 원본 브라켓과 광학 프레임에 하우징 대체 형상과 RGB-D 센서를 사용합니다.

## 공통 실행 방법

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2 조합을 사용합니다. 검증용 체크아웃은 아래 브랜치와 팀 저장소 커밋을 사용합니다. `repair_project` 접근 권한이 필요합니다. ROS 2 Jazzy 기본 환경이 설치되어 있고 관련 패키지가 필요한 경우 다음 명령을 실행합니다.

```bash
sudo apt install python3-colcon-common-extensions python3-venv python3-scipy \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-moveit \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

### 최초 1회 빌드

```bash
mkdir -p ~/3rd_project_ws/src
git clone --branch verify/gpu-workstation https://github.com/CHOI-510/mobile_manipulator_set.git ~/3rd_project_ws/src/mobile_manipulator_set
git clone https://github.com/CHOI-510/rokey10_b2_3rd_project.git ~/3rd_project_ws/src/repair_project
git -C ~/3rd_project_ws/src/repair_project checkout --detach ff4d13d20c90248c9aeb7d7f969b7f412711d9ff
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-up-to mobile_manipulator_set
source install/setup.bash
ros2 pkg prefix nav2_lifecycle_manager
ros2 launch mobile_manipulator_set testbed.launch.py --show-args
```

`ros2 pkg prefix`가 Nav2 설치 경로를 출력하고 `--show-args`가 성공하면 통합 시험을 시작할 수 있습니다. 다른 PC는 `package.xml` 런타임 의존성과 Gazebo Harmonic·MoveIt 2·Nav2 Jazzy를 설치해야 합니다. 독립 MuJoCo·Gymnasium 시험은 각각 `requirements-mujoco.txt`와 `requirements-learning.txt`를 Python 가상환경에 설치합니다. Isaac Sim 의존성은 GPU PC의 Isaac Sim 5.1.0 Python 런타임과 ROS 2 bridge extension입니다.

두 저장소는 같은 `src/`에 각각 배치합니다. `--packages-up-to mobile_manipulator_set`으로 같은 소스의 `repair_common`과 `repair_interfaces`까지 빌드합니다. 기존 작업본이 있는 PC에서는 별도 새 워크스페이스를 사용하고 같은 상대 경로로 실행합니다. 로컬 기준으로 단독 시험할 때 각 ROS 터미널에서 아래 환경을 동일하게 적용합니다.

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ridgeback_pick_117
```

### 터미널 1 · Gazebo와 MoveIt 2 실행

```bash
ros2 launch mobile_manipulator_set pick.launch.py
```

Gazebo GUI와 D455 센서가 필요하면 위 명령 대신 다음을 실행합니다. 서버에서 화면 없이 기준 파지를 확인할 때는 기본 명령으로 실행합니다.

```bash
ros2 launch mobile_manipulator_set pick.launch.py gz_flags:="-v 3" camera:=true
```

MoveIt 로그에 `You can start planning now!`가 나오면 다음 단계로 진행합니다. `camera:=true`일 때 Gazebo의 플러그인 메뉴에서 **Image Display**를 추가해 `/ridgeback/d455/image` 또는 `/ridgeback/d455/depth_image`를 선택할 수 있습니다.

### 터미널 2 · 자동 주차, 파지, 기록

위의 공통 ROS 환경을 적용한 새 터미널에서 실행합니다.

```bash
ros2 control list_controllers
ros2 run mobile_manipulator_set record_pick runs/pick-01 --ros-args -p use_sim_time:=true
```

`joint_state_broadcaster`, `drive_controller`, `arm_controller`, `gripper_controller`가 `active`여야 합니다. 완료하면 `runs/pick-01/trajectory.json`에 주차·부품 초기 자세와 관절 궤적, `gazebo.json`에 실측값과 성공 여부가 저장됩니다. 재시험할 때는 Gazebo를 재시작하고 `runs/pick-02`처럼 새 결과 경로를 사용합니다.

### 터미널 3 · MuJoCo 단독 재생

새 터미널에서 Python 환경을 만들면 Gazebo나 ROS 2 없이 저장소의 기준 궤적부터 시험할 수 있습니다.

```bash
cd ~/3rd_project_ws
python3 -m venv .venv
.venv/bin/python -m pip install -r src/mobile_manipulator_set/requirements-mujoco.txt
PYTHONPATH=src/mobile_manipulator_set .venv/bin/python -m mobile_manipulator_set.replay \
  src/mobile_manipulator_set/reference/trajectory.json --viewer
```

직접 기록한 궤적을 화면 없이 5회 반복하려면 같은 터미널에서 다음을 실행합니다.

```bash
PYTHONPATH=src/mobile_manipulator_set .venv/bin/python -m mobile_manipulator_set.replay \
  runs/pick-01/trajectory.json --episodes 5 --report runs/pick-01/mujoco.json
```

`gazebo.json`과 `mujoco.json`의 `trajectory_sha256`이 같으면 동일한 파일을 사용한 것입니다. Gazebo에서는 55 mm 이상 들어 올린 상태에서 양쪽 패드 접촉을 1초 이상 확인하고, 주차 후 베이스 평면 이동은 25 mm 이하여야 합니다. MuJoCo에서는 같은 상승 기준과 유지 구간의 양쪽 패드 접촉을 확인합니다. 실패 단계는 각 결과의 `grasp_success`, Gazebo의 `stage`와 `error`로 확인합니다.

`reference/` 기준 실행에서는 Gazebo가 0.592 m 주행 후 주차했고, 최소 139.2 mm 높이에서 양쪽 패드 접촉을 1.14초간 유지했습니다. MuJoCo는 5/5회 성공했고 최소 상승량은 138.2 mm였습니다.

## 담당별 첫 실행

모든 ROS 명령은 앞의 공통 환경을 적용한 `~/3rd_project_ws`에서 실행합니다. 두 터미널이 같은 `ROS_DOMAIN_ID`와 `GZ_PARTITION`을 써야 합니다.

### 로봇팔 담당

터미널 1에서 정차 위치에 로봇을 띄웁니다. 터미널 2에서 PICK·PLACE 클라이언트를 실행합니다.

```bash
ros2 launch mobile_manipulator_set testbed.launch.py mode:=arm
ros2 run mobile_manipulator_set testbed_scenarios client --mode arm
```

정상 실행은 `pregrasp → approach → close → lift → transfer → lower → release → retreat`를 보고하고 `result=success`를 반환합니다. MoveIt 장면에 파지한 물체를 부착해 이송을 계산하고, Gazebo에서는 손가락을 열어 작업대 위 `tray` 지정 위치에 내려놓습니다. 기존 직접 제어로 시험하려면 팀 Action에 품목과 자세를 보낼 수 있습니다.

```bash
ros2 action send_goal /robot1/pick_place repair_interfaces/action/PickPlace \
  '{mode: 0, item: part_A, pose: {header: {frame_id: map}, pose: {position: {x: 0.91, y: 0.0, z: 0.79}, orientation: {w: 1.0}}}}'
ros2 action send_goal /robot1/pick_place repair_interfaces/action/PickPlace \
  '{mode: 1, item: part_A, preset: tray}'
```

`vision:=ground_truth`는 Gazebo 부품 실측 자세를 `map`으로 제공합니다. `vision:=rgbd`는 D455 RGB의 주황색 부품 영역을 깊이로 역투영하고 TF를 적용해 `robot1/base_link`로 반환합니다. 이 모드는 작업대 높이와 정렬된 사각 부품을 가정합니다. RGB-D 클라이언트는 집기 전에 카메라 관측 자세로 이동하는 `testbed_survey`를 호출합니다.

```bash
ros2 launch mobile_manipulator_set testbed.launch.py mode:=arm vision:=rgbd gz_flags:="-v 3"
ros2 run mobile_manipulator_set testbed_scenarios client --mode arm --vision rgbd
```

카메라 토픽은 `/ridgeback/d455/{image,depth_image,camera_info}`입니다. `map`·`world`, `chassis_link`, 팀 base 프레임 및 TF로 연결된 입력 프레임을 받습니다. 이동이 실패하면 Action 상태와 `/robot1/testbed_status`의 결과 코드를 함께 확인합니다.

### 주행 담당

터미널 1에서 팔과 MoveIt 없이 메카넘 씬을 띄우고 터미널 2에서 주행 측정기를 실행합니다.

```bash
ros2 launch mobile_manipulator_set testbed.launch.py mode:=drive
ros2 run mobile_manipulator_set drive_probe --report /tmp/ridgeback-drive.json --ros-args -p use_sim_time:=true
```

전진·후진·좌우 횡이동·회전에 대해 Gazebo 월드 실측 변위를 베이스 축으로 환산하고, 휠 odom 변위와 비교합니다. `/drive_controller/reference`의 입력은 `TwistStamped`, 휠 odom은 `/drive_controller/odometry`, TF는 `odom → chassis_link`입니다. 각 동작은 정지까지 확인합니다. 메카넘 씬은 Gazebo에서 원통형 휠의 수직 지지와 롤러 효과를 근사한 힘·토크를 분리합니다. 휠 피드백과 Gazebo 실제 운동을 비교하는 제어 시험용 모델입니다.

측정을 마친 뒤 Nav2 시험은 새 씬에서 시작합니다.

```bash
ros2 launch mobile_manipulator_set testbed.launch.py mode:=drive nav2:=true
ros2 run mobile_manipulator_set testbed_scenarios client --mode drive
```

Nav2가 작업대 정적 지도를 사용해 목표 앞 접근점까지 경로 주행하고, Gazebo 월드 자세 피드백으로 원점에 정밀 주차합니다. 성공 결과에는 주차 오차와 `drive_stopped=true`가 모두 필요합니다. 이 씬의 `map → odom`은 스폰 좌표에 맞춘 고정 초기 정렬입니다. 센서 위치추정, 동적 장애물과 다중 로봇 주행은 추가 검증 범위입니다. [Nav2 Jazzy 컨트롤러 설정](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/)

### 전체 통합

한 번 실행할 때는 앞 터미널에서 런치를 띄우고 뒤 터미널에서 클라이언트를 실행합니다.

```bash
ros2 launch mobile_manipulator_set testbed.launch.py nav2:=true
ros2 run mobile_manipulator_set testbed_scenarios client
```

팀 메시지 타입과 토픽 이름을 사용합니다. `MoveTo`와 `PickPlace`의 결과는 `bool success`이고 피드백 필드는 비어 있습니다. 목표 ID별 진행 단계와 결과 코드, 정지·접촉·오차는 `/robot1/testbed_status`에 발행합니다. 팀과 별도로 호출하려면 테스트베드 클라이언트 또는 표준 `ros2 action send_goal`을 사용합니다. 관제만 분리 검증할 때는 팀 `ros2 launch repair_bringup robot.launch.py ns:=robot1 use_fake:=true`와 `ros2 run repair_vision fake_detect_server`를 사용합니다.

반복 시험은 실행 중인 testbed 런치 없이 실행합니다. 출력 디렉터리는 새 경로여야 합니다.

```bash
ros2 run mobile_manipulator_set testbed_scenarios repeat runs/workcell-01 --seed 100 --repeats 2
```

정상, 인식 실패, 파지 실패, 주차 타임아웃, 주차 취소를 매 시드에서 새 Gazebo 세션으로 실행합니다. `--nav2`를 붙이면 정상 및 이동이 필요한 시나리오가 Nav2를 거칩니다. 타임아웃·취소 시나리오는 움직이는 베이스에서 명령 중단과 정지 판정을 재현합니다. 각 회차는 실패 시 새 세션에서 한 번 재시도하며 첫 시도 디렉터리·로그도 보존합니다. `summary.json`, 회차별 `result.json`, 시도별 `launch.log`와 `client.log`가 생성됩니다. Gazebo 시드, 정상 성공률과 기대 결과 일치율, 소요 시간, 로봇-작업대·예상 밖 부품 접촉, 낙하, 주차·배치 오차를 확인합니다. 통합 성공에는 정밀 주차 후 `drive_stopped=true`가 필요합니다.

### Nav2 + D455 RGB-D + Pick & Place 반복 검증

빌드한 워크스페이스에서 아래 명령을 실행합니다. 결과 폴더는 현재 디렉터리 기준으로 만들어지므로 예제는 패키지 디렉터리의 `runs/`에 원시 로그를 보관합니다.

```bash
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
cd src/mobile_manipulator_set
ros2 run mobile_manipulator_set testbed_scenarios repeat runs/nav2-rgbd-01 \
  --nav2 --vision rgbd --scenario normal --seed 200 --repeats 3
```

예상 결과는 3개 시드(200–202) 각각의 새 Gazebo 세션에서 `nav2_staging → precision_parking → pregrasp → approach → close → lift → transfer → lower → release → retreat` 완료, `result=success`, `passed=true`, Detect 프레임 `robot1/base_link`, `drive_stopped=true`, `part_dropped=false`입니다. `steps.detect_pose_xyzw`는 D455 RGB·깊이 영상과 광학 TF로 계산한 위치이며 Gazebo 부품 자세는 인식 입력으로 사용하지 않습니다. Gazebo 실측 자세는 주차·상승·배치·접촉 오차 평가에 사용합니다. 위치 오차 mm, 회차 소요 시간, 접촉·낙하, 단계별 결과 및 retry는 `summary.json`과 회차별 `result.json`에서 확인합니다. 첫 시도 실패가 있으면 원시 로그를 지우지 말고 재시도 결과와 함께 보존합니다.

## 궤적 비교와 강화학습

```bash
.venv/bin/python -m pip install -r src/mobile_manipulator_set/requirements-learning.txt
export PYTHONPATH=src/mobile_manipulator_set
.venv/bin/python -m mobile_manipulator_set.compare \
  runs/pick-01/trajectory.json runs/pick-01/gazebo.json runs/pick-01/mujoco.json
.venv/bin/python -m mobile_manipulator_set.learning \
  src/mobile_manipulator_set/reference/trajectory.json --seed 100 --episodes 12 --xy-error-m .04 \
  --report /tmp/ridgeback-learning.json
```

`compare`는 파일 및 두 보고서의 해시, 유지 구간 최소 상승량과 양쪽 패드 접촉, MuJoCo 성공 회수를 검사합니다. Gymnasium 환경은 시드별 XY 오차를 주고 접근이 끝난 순간의 관절 위치·속도와 부품 상대 위치를 관측으로 제공합니다. 한 번의 정규화된 행동을 단계 사이에서 최대 ±150 ms의 닫기 보정으로 변환하고, 홀드 결과에 따라 성공 보상과 보정량 페널티를 계산해 종료합니다. 동일 시드의 무보정 정책과 간단한 휴리스틱 정책을 평가합니다. 기준 장면에서 보정값 0은 원본 재생과 결과가 같아야 합니다. `repeat --learning-report /tmp/ridgeback-learning.json`으로 같은 통합 보고서에 MuJoCo의 정책별 비교를 첨부할 수 있습니다. Gazebo의 실시간 팔 제어에는 MuJoCo 정책이 적용되지 않습니다.

## Isaac Sim 5.1 · 팀 GPU

팀 `isaacpjt/repair_shop/sim_config.yaml`에서 정비소·로봇 USD와 스폰 위치를 읽습니다. 실제 공유 파일 위치는 `--shop-usd`와 `--robot-usd`로 바꿀 수 있습니다. USD 내 articulation, chassis, TCP, optical, 렌더 카메라 위치가 다른 경우 각각의 prim 경로를 인자로 지정합니다. 상대 prim 경로의 기준은 `/World/robot1`입니다.

```bash
# 별도 Isaac 터미널. ROS_DOMAIN_ID는 ROS 터미널과 일치
~/isaacsim/python.sh src/mobile_manipulator_set/isaac/bridge.py \
  src/repair_project/isaacpjt/repair_shop/sim_config.yaml \
  --shop-usd /path/to/shop.usd --robot-usd /path/to/ridgeback.usd --headless

# ROS 터미널
ros2 run mobile_manipulator_set isaac_drive --ros-args -p use_sim_time:=true
ros2 topic echo /robot1/joint_states --once
ros2 topic echo /robot1/wrist_cam/camera_info --qos-reliability best_effort --once
ros2 topic echo /robot1/tf --once
ros2 run tf2_ros tf2_echo chassis_link d455_camera_optical_frame --ros-args --remap /tf:=/robot1/tf
```

브리지는 공통 6축 팔·그리퍼·4륜 관절 이름과 `gripper_center`, `d455_camera_optical_frame`을 검사합니다. Isaac 시각으로 `/clock`, 관절 상태·odom·TF·RGB-D를 발행하고 `/robot1/joint_command`를 구독합니다. `isaac_drive`는 팀 `/robot1/cmd_vel`의 `Twist`를 휠 속도로 변환해 속도 입력이 끊기면 0을 발행합니다. USD의 카메라 광학 축, 토픽, 이동·정지, 팔·그리퍼 구동 검증은 팀 GPU에서 실행합니다. [Isaac Sim 5.1 관절 제어](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_manipulation.html) · [TF·odom](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_tf.html) · [카메라](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_camera_publishing.html)

### 팀 GPU 실행 순서와 엔진 연결 지점

팀 설정은 [sim_config.yaml](../repair_project/isaacpjt/repair_shop/sim_config.yaml)입니다. 기본 USD는 이 YAML 옆의 `assets/shop.usd`, `assets/robot.usd`이며 현재 체크아웃에는 파일이 없어 팀 공유 경로를 받아야 합니다. Isaac Sim **5.1.0**의 `python.sh`에서 `isaacsim.ros2.bridge` extension이 활성인지 확인합니다. prim 인자는 `/World/robot1` 아래의 상대 경로입니다. 기본값은 articulation/chassis=`chassis_link`, TCP=`gripper_center`, optical=`d455_camera_optical_frame`, 카메라=`d455_camera_optical_frame/D455RenderCamera`입니다. 팀 USD 구조가 다르면 실제 prim 경로를 확인해 인자로 바꿉니다.

```bash
# USD 및 prim 경로만 확인
~/isaacsim/python.sh src/mobile_manipulator_set/isaac/bridge.py \
  src/repair_project/isaacpjt/repair_shop/sim_config.yaml \
  --shop-usd /team/usd/shop.usd --robot-usd /team/usd/robot.usd --validate-paths

# ROS 터미널은 같은 ROS_DOMAIN_ID로 설정한 뒤 브리지와 주행 어댑터 실행
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run mobile_manipulator_set isaac_drive

# Isaac 터미널
~/isaacsim/python.sh src/mobile_manipulator_set/isaac/bridge.py \
  src/repair_project/isaacpjt/repair_shop/sim_config.yaml \
  --shop-usd /team/usd/shop.usd --robot-usd /team/usd/robot.usd
```

브리지가 재생 중일 때 순서대로 확인합니다.

1. `/clock`이 증가하고 `/robot1/joint_states`가 6축 팔·그리퍼·4륜 관절명을 내는지 확인합니다. 현재 repair_project TF 계약은 토픽 `/robot1/tf`, 내부 frame ID는 `odom`, `chassis_link`, `gripper_center`, `d455_camera_optical_frame`처럼 robot 접두사 없이 사용합니다. bridge의 raw TF graph는 현재 `nodeNamespace`·topic 설정을 명시하지 않으므로 GPU 실행 전 `/robot1/tf`로 발행되도록 연결하고 확인합니다. `/robot1/odom`의 위치·속도와 TF가 같이 변하는지 검사합니다.
2. `/robot1/wrist_cam/rgb`, `/robot1/wrist_cam/depth`, `/robot1/wrist_cam/camera_info`를 수신해 640 × 480 영상, 깊이, `d455_camera_optical_frame`을 확인합니다. 테스트 표적을 보이게 배치하고 RGB·깊이 정합과 optical 축 방향을 확인합니다.
3. `isaac_drive`를 켜고 `/robot1/cmd_vel`에 저속 전진·후진·좌우 횡이동·회전 `geometry_msgs/msg/Twist`를 각각 입력합니다. 휠 `joint_command`가 움직이고 실제 USD 베이스·odom·TF가 같은 방향으로 변하는지 확인한 다음 입력을 끊어 워치독 정지를 확인합니다.
4. `/robot1/joint_command`로 팔의 저속 시험 자세와 그리퍼 열기·닫기를 실행합니다. 관절 제한, 관절명, 그리퍼 방향과 TCP 위치를 확인합니다. 팀 `repair_manipulator`의 `PickPlace` Action은 Isaac 쪽 `/robot1/arm_cmd`·`/robot1/arm_result` 문자열 계약으로 전달되며 현재 팔 상태머신은 TODO입니다. testbed의 Gazebo MoveIt Action 경로는 `/arm_controller/follow_joint_trajectory`를 직접 사용하므로 Isaac에서 MoveIt PICK·PLACE를 확인하려면 `JointState` controller adapter를 별도로 연결해야 합니다.
5. Nav2의 map→odom 초기 정렬을 팀 `spawn` 위치 `[-2, -6, -1.57]`에 맞춥니다. `/robot1/cmd_vel` 연결 후 접근 경로, 취소·timeout 후 정지, 정밀 주차 위치·각도 오차를 확인합니다. 마지막에 Nav2 주차 → RGB-D Detect → MoveIt Pick → Place 통합을 반복합니다.

현재 Gazebo 주차는 `Drive`의 `/model/ridgeback/pose` 실측 토픽과 `/drive_controller/{cmd_vel,odom}`을 사용합니다. Gazebo 센서 입력은 `/ridgeback/d455/{image,depth_image,camera_info}`입니다. Isaac 브리지는 `/robot1/odom`, `/robot1/wrist_cam/{rgb,depth,camera_info}`, `/robot1/joint_states`, `/robot1/joint_command`를 사용하도록 구성하지만 TF를 팀 표준 `/robot1/tf`로 내보내는 설정은 연결·검증이 필요합니다. Isaac 연결에는 Gazebo world pose 대신 팀 map/localization 또는 Isaac ground-truth odom을 정밀 주차 입력으로 쓰는 어댑터, Nav2 `cmd_vel`→`/robot1/cmd_vel` 연결, D455 토픽 remap 및 optical TF 확인이 필요합니다. `repair_common/names.py`의 팀 팔 인터페이스는 `/robotN/arm_cmd`와 `/robotN/arm_result`이며 `PickPlace` Action은 그 문자열 adapter를 통과합니다. testbed의 Gazebo MoveIt은 `FollowJointTrajectory` Action을 직접 호출하므로 Isaac에서 MoveIt 궤적을 쓰려면 `JointState` controller adapter가 필요합니다. `reference/trajectory.json`은 Gazebo/MoveIt 기록이고 `replay.py`는 MuJoCo 전용 실행기입니다. Isaac에서 같은 궤적을 시험하려면 관절명·시간·명령 인터페이스 변환이 추가되어야 합니다.

팀 USD가 저장소에 없고 로컬 GPU 런타임도 확인할 수 없어 실제 씬·OmniGraph·주행·센서·관절·Nav2·MoveIt 연결은 **팀 GPU 검증 대기**입니다. 위 명령과 확인 순서는 검증 절차이며 실행 결과를 의미하지 않습니다.

## 검증 결과 · 2026-12-11

> 아래 결과는 **중앙 장착(팔 전방 이동 전)** 기준입니다. 전방 장착 재검증 범위는 맨 위 「팔 전방 장착 · 2026-12-12」를 보세요.

[검증 결과 JSON](reference/testbed_validation.json)에 실행별 수치와 MuJoCo 정책별 시드 결과를 보관했습니다. 빌드는 `~/3rd_project_ws`를 기준으로 별도 임시 오버레이에서 통과했습니다.

| 항목 | 실행 결과 |
| --- | --- |
| 기존 Gazebo·MoveIt 2 | 직선 주차·기준 파지 기록 성공. 최소 상승 139.28 mm, 양쪽 패드 접촉 유지 1.14 s. |
| 기존 Nav2·실측 자세 | 이전 ground-truth 통합 시험에서 Nav2 접근과 정밀 주차 성공. 주차 오차 9.30 mm, 지정 위치 배치 오차 0.25 mm. 이 결과는 D455 RGB-D 인식 시험과 별도입니다. |
| D455 팔 단독 | RGB `rgb8`, 깊이 `32FC1`, `CameraInfo` 640 × 480을 수신했습니다. `d455_camera_optical_frame`의 RGB-D 추정 자세(`robot1/base_link`)를 사용해 집기·배치를 완료했습니다. |
| 팔 없는 메카넘 | 최신 시험에서 전진 113 mm, 후진 142 mm, 좌·우 횡이동 143·146 mm, 회전 0.378 rad. 휠 odom·TF와 각 명령 후 정지를 확인했습니다. 이동 축의 최대 odom 오차는 35 mm였습니다. |
| Nav2 + D455 RGB-D 통합 | 최종 동일 코드로 새 Gazebo 세션 3회(시드 200–202) 성공. 완료 시간 297.61·277.20·349.48 s, 주차 오차 11.84·10.87·10.91 mm, 배치 오차 0.257·0.658·0.344 mm. Detect 프레임은 모두 `robot1/base_link`; 정지 확인, 낙하 없음, 로봇-작업대 및 예상 밖 부품 접촉 0건. seed 201은 첫 파지 실패 후 새 세션 재시도에서 성공했다. |
| Gazebo ↔ MuJoCo | 새 Gazebo 기록의 SHA-256과 MuJoCo 입력 해시가 일치했습니다. MuJoCo 5/5회 성공, 최소 상승 138.24 mm와 양쪽 패드 접촉 확인. |
| Gymnasium | 무보정이 원본 재생과 일치했습니다. 시드 100–111과 ±40 mm XY 편차에서 기준·보정 정책 모두 6/12회 성공했습니다. |
| 실패 및 취소 | 독립 실행에서 인식 실패, 빗나간 실제 파지, 주차 타임아웃 및 취소의 결과 코드를 확인했습니다. 주차 타임아웃과 취소에서는 베이스가 각각 47 mm와 39 mm 이동한 뒤 odom과 실측 자세에서 정지를 확인했습니다. |
| Isaac Sim | 팀 YAML·prim 경로 검사 fixture와 ROS-side 휠 변환·0 속도 워치독 확인. 실제 팀 USD·GPU가 없어 씬·OmniGraph·센서·`/robot1/tf`·관절·`arm_cmd`/`arm_result`·Nav2·MoveIt 연결은 검증 대기입니다. 확인 순서는 위의 Isaac 절을 따릅니다. |
| 기록된 시험의 Git 상태 | mobile은 `8b35f17` 기반 작업본이었고 `repair_project`는 시험 시작 시 `76cf6d4`, 최종 확인 시 `ff4d13d`였습니다. 기록된 시뮬레이션은 기존 ROS 설치본으로 실행했습니다. GPU PC에서 두 소스를 함께 빌드한 뒤 같은 통합 시험을 다시 실행합니다. |

회차별 수치와 재시도 이력은 [검증 결과 JSON](reference/testbed_validation.json)에 있습니다. `runs/nav2-rgbd-01`~`runs/nav2-rgbd-06`은 기록을 만든 PC의 로컬 로그 경로입니다. 최초 요청 배치에서는 seed 201의 `drive_stopped=false`를 기존 실행기가 성공 처리했으며 이후 수정했습니다. 같은 코드의 최종 3회 배치에서는 seed 201의 첫 파지 시도가 실패해 자동으로 새 세션에서 재시도했고, 나머지 2회는 첫 시도에 성공했습니다. 재시도 전 Nav2 lifecycle 응답 지연, 125초 팔 제한 초과, RGB-D 프레임 동기 지연, 주차 timeout 로그도 보존했습니다. 주행 정지 확인은 최대 6초 기다리며, 팔 deadline은 서버 210초/client 240초입니다. D455 동기 허용 폭은 80 ms입니다. Nav2가 시스템 ROS에 없는 개발 PC에서는 현재 검증처럼 사용자 로컬 Nav2 prefix를 source하거나 ROS Jazzy의 `ros-jazzy-navigation2 ros-jazzy-nav2-bringup`을 설치해야 합니다. Isaac GPU 의존성은 별도이며 Nav2 시험에는 필요합니다.

## 팀 공유용 커밋과 `repair.repos` 등록안

공용 GPU PC 시험용 브랜치는 `verify/gpu-workstation`입니다. 팀 GPU에서 검증한 뒤 팀 배포에 사용할 커밋 SHA를 고정합니다. 아래는 `repair_project/repair.repos` 등록안입니다.

```yaml
repositories:
  mobile_manipulator_set:
    type: git
    url: https://github.com/CHOI-510/mobile_manipulator_set.git
    version: "<팀 검토 후 승인한 커밋 SHA>"
```

작업 시작 전 저장소 상태와 원래 기준 기록은 [HANDOFF.md](HANDOFF.md)를 참고합니다.
