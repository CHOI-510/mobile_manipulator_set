# Mobile Manipulator Set

Ridgeback 한 대가 직선으로 약 60 cm를 주행해 작업대 앞에 주차합니다. MoveIt 2가 UR10e와 Robotiq 2F-140의 접근·닫기·상승 명령을 만들고 Gazebo가 실행합니다. MuJoCo는 기록된 주차 자세에서 같은 관절 명령을 재생합니다.

첨부 ZIP의 Ridgeback, UR10e, Robotiq 2F-140 URDF·메쉬와 D455 원본 USD·재질을 `assets/`에 넣었습니다. 원본 카메라 파일은 `assets/rsd455/rsd455.usd`입니다. 카메라는 ZIP의 D455 브라켓과 URDF 광학 프레임에 D455 크기의 하우징을 붙였습니다. 센서 외부 파라미터는 ZIP의 URDF 기준입니다. 이 데모의 주차와 파지 목표값은 Gazebo 실측 자세를 사용합니다.

## Gazebo와 MoveIt 2

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, `gz_ros2_control`을 사용합니다. 이 저장소를 `~/cobot3_ws/src/mobile_manipulator_set`에 두고 명령은 `~/cobot3_ws`에서 실행합니다.

```bash
cd ~/cobot3_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-select mobile_manipulator_set
source install/setup.bash
unset CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ridgeback_pick_117
ros2 launch mobile_manipulator_set pick.launch.py
```

Gazebo 창을 열려면 `gz_flags:="-v 3"`을 추가하세요. 렌더링 환경에서 `camera:=true`로 RGB-D 센서를 켤 수 있습니다. 토픽은 `/ridgeback/d455/image`, `/ridgeback/d455/depth_image`, `/ridgeback/d455/camera_info`입니다.

Gazebo가 실행 중인 상태에서 새 터미널을 열고 같은 워크스페이스에서 기록합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
unset CYCLONEDDS_URI ROS_STATIC_PEERS
export ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ridgeback_pick_117
ros2 run mobile_manipulator_set record_pick runs/pick-01 --ros-args -p use_sim_time:=true
```

반복할 때는 Gazebo를 재시작하고 새 출력 경로를 지정합니다. `trajectory.json`에는 주차 자세, 부품 시작 자세, 관절 초기값, 컨트롤러가 수락한 시간·위치·속도·가속도 명령을 저장합니다. `gazebo.json`에는 실제 부품 위치, 관절 상태, 패드 접촉과 성공 여부를 저장합니다. 성공 기준은 최소 55 mm 높이에서 1초 이상 양쪽 패드 접촉을 유지하고 주차 후 평면 이동이 25 mm 이하인 것입니다. 실패한 경우 `gazebo.json`에서 실패 단계와 원인을 확인할 수 있습니다.

## MuJoCo 재생

새 터미널에서 같은 워크스페이스를 엽니다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r src/mobile_manipulator_set/requirements-mujoco.txt
PYTHONPATH=src/mobile_manipulator_set .venv/bin/python -m mobile_manipulator_set.replay \
  runs/pick-01/trajectory.json --episodes 5 --report runs/pick-01/mujoco.json
```

기준 궤적을 바로 실행하려면 아래처럼 지정하세요.

```bash
PYTHONPATH=src/mobile_manipulator_set .venv/bin/python -m mobile_manipulator_set.replay \
  src/mobile_manipulator_set/reference/trajectory.json --episodes 5
```

`--viewer`로 재생 화면을 볼 수 있습니다. MuJoCo는 주차한 베이스를 고정하고 부품과 그리퍼의 접촉을 계산합니다. 두 결과 파일의 `trajectory_sha256`이 같으면 동일한 관절 명령 파일을 사용한 것입니다.

## 검증 기록

`reference/`에 실제 검증에 사용한 궤적과 결과가 들어 있습니다. MuJoCo 재생 명령에서 입력을 `src/mobile_manipulator_set/reference/trajectory.json`으로 지정하면 기준 궤적을 재생할 수 있습니다. Gazebo에서 0.592 m 주행 후 주차했고, 파지 유지 구간 1.14초 동안 최소 139.2 mm 들어 올렸습니다. 같은 파일을 재생한 MuJoCo는 5/5회 성공했고 최소 상승량은 138.2 mm였습니다. 두 엔진 모두 유지 구간에서 양쪽 패드 접촉을 확인했습니다. `camera:=true`로 별도 실행했을 때 RGB, 깊이, 카메라 정보가 640×480 및 `d455_camera_optical_frame`으로 수신되었습니다.

## 파지 보정 강화학습 연결

`Replay.reset(part_offset=...)`으로 부품 초기 위치를 바꾸고, `advance_to_correction()`으로 접근이 끝날 때까지 재생하면 관절 위치·속도와 TCP 기준 부품 상대 위치를 얻습니다. `set_close_shift(seconds)`에서 기록된 단계 간 여유 범위 안에서 최대 ±150 ms까지 닫기 시간을 조정할 수 있습니다. `run()`은 남은 동작의 최소 상승량, 양측 접촉, 파지 성공 여부를 반환합니다. 이 메서드를 Gymnasium의 `reset()`과 `step(action)`에 연결할 수 있습니다. `0.0`을 주면 기준 타이밍을 그대로 사용합니다.
