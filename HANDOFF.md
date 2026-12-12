# Mobile Manipulator Set 개발 인수인계

2026-12-11 기준 · `~/3rd_project_ws/src/mobile_manipulator_set` · ROS 2 패키지 `0.1.0`

기존 Ridgeback + UR10e + Robotiq 2F-140 + D455 Gazebo/MoveIt 데모와 기준 궤적을 보존하며 7단계 공통 테스트베드를 구현했다. Gazebo·Nav2·실제 D455 RGB-D 인식·Pick·Place는 새 세션 3회에서 완료했다. 실제 팀 Isaac USD와 GPU에서만 수행할 검증은 대기 중이다.

> **2026-12-12 변경 · 팔 전방 장착** (브랜치 `feat-front-arm-mount`)
> - URDF `mid_mount_joint` origin `0 0 0.06` → `0.25 0 0.06` (회전 없음). 협동3 Isaac `environment_setting_robot1_nav_05_front_arm.usd`(rokey10_b2_3rd_project PR #29)와 같은 값이다.
> - `model.ARM_FORWARD = .25`: 주차 위치(월드 원점)는 그대로 두고 `TABLE_CENTER`·`PART_CENTER`, `pick_place.py`의 트레이 preset·카메라 survey 자세를 같은 만큼 앞으로 옮겼다. Nav2 맵의 작업대 영역은 `TABLE_CENTER`에서 따라온다.
> - 재검증 완료: `record_pick` 기본 파지 (Gazebo 139.1 mm, 베이스 이동 0.06 mm) · 같은 궤적 MuJoCo 5/5 (138.2 mm). `reference/trajectory.json`·`gazebo.json`·`mujoco.json` 교체.
> - 미재검증: `testbed.launch.py` 시나리오(Nav2·adapter Pick/Place·RGB-D), `camera:=true`, Isaac 브리지. 아래 본문과 `reference/testbed_validation.json`은 12/11 중앙 장착 기준이다.

## 1. 저장소 상태와 문서

| 항목 | 확인 결과 |
| --- | --- |
| mobile 저장소 | 기존 데모 기준은 `8b35f17e0371e1b0a25962cebc041810ccca7990`이다. 테스트베드 코드와 검증 기록은 공용 GPU PC용 `verify/gpu-workstation`에 담는다. |
| 현재 변경 | 기존 README 변경에 7단계 코드·런치·설정·HANDOFF·검증 JSON을 추가했다. 반복 시험 기록은 `reference/testbed_validation.json`에 있고, 원시 로그는 검증을 수행한 PC의 `runs/nav2-rgbd-01`~`06`에 있다. |
| repair 저장소 | 테스트 시작 시 `feat-2-db-equipment-docs`, HEAD `76cf6d42f11ad0ce06d8c8697e1d4c87317cc39a`. 실행 중 main으로 fast-forward되었고 최종 확인 시 clean `main`, HEAD `ff4d13d20c90248c9aeb7d7f969b7f412711d9ff`이다. workspace 기존 install의 `repair_common`·`repair_interfaces`를 사용했고 source branch는 재빌드하지 않았다. refs 간 `repair_interfaces`는 동일하지만 `repair_common/names.py`에 `ARM_CMD`/`ARM_RESULT`, `/robotN/tf` 계약이 추가됐다. 이 최신 계약으로 시뮬레이션을 재실행한 것은 아니다. |
| 빌드 | `~/3rd_project_ws`에서 colcon을 실행했다. 기존 install을 덮지 않도록 build/install/log를 `/tmp/mobile-testbed-build`에 둔 격리 오버레이 빌드 통과. |
| 설계 자료 | 현재 [README.md](README.md)가 이 패키지의 설계·운영·로드맵 문서다. `main`의 초기 README는 이전 경로와 기준 데모 검증 이력을 보여 준다. 패키지와 현재 워크스페이스에서 `AGENTS.md`, 패키지 전용 `docs/`, CI 설정, 자동 테스트 소스는 발견되지 않았다. 팀 시스템 설계는 아래의 별도 `repair_project`에 있다. |
| 경로 이전 | 예전 `~/cobot3_ws/src/`는 비어 있다. 이전 CMake 캐시와 설치 링크는 옛 소스 경로를 가리킨다. 현 워크스페이스의 CMake 캐시와 설치된 `pick.launch.py` 심볼릭 링크는 현재 경로를 가리킨다. 실행 셸은 현재 워크스페이스의 오버레이를 사용한다. |

## 2. 디렉터리와 실행 흐름

```text
mobile_manipulator_set/
├── README.md / HANDOFF.md           재현 가능한 실행·검증 안내 및 인수인계
├── .gitignore / .gitattributes      생성물 제외 및 MDL 줄 끝 설정
├── package.xml / CMakeLists.txt     ament_cmake + ament_cmake_python 빌드·설치
├── requirements-mujoco.txt          독립 재생용 Python 의존성
├── assets/
│   ├── ridgeback_ur10e_2f140.urdf   통합 모델
│   ├── ridgeback/meshes/           베이스 STL
│   ├── ur10e/meshes/               시각 DAE, 충돌 STL
│   ├── robotiq_2f_140/meshes/       그리퍼·어댑터 시각 및 충돌 메쉬
│   └── rsd455/                     D455 USD와 Materials/ (MDL·텍스처)
├── config/                          controllers, Nav2 및 BT 설정
├── isaac/bridge.py                  팀 USD/ROS 2 브리지 예제
├── launch/                          Gazebo 기본 및 통합 테스트베드 런치
├── scripts/                         record, drive probe, adapter, scenario 진입점
├── mobile_manipulator_set/
│   ├── model.py / recorder.py        공통 모델과 기존 Gazebo/MoveIt 기준 기록
│   ├── drive.py / traction.py        주행·정밀 주차·odom/TF·메카넘 모델
│   ├── adapter.py / pick_place.py    팀 Action/Detect·RGB-D·Pick/Place
│   ├── scenarios.py / sim_clock.py   새 세션 반복·오류 주입·Gazebo clock 복구
│   ├── replay.py / compare.py         MuJoCo 재생·해시·접촉 비교
│   └── learning.py / isaac_drive.py  Gymnasium 및 Isaac 휠 명령 변환
└── reference/
    ├── trajectory.json             Gazebo 컨트롤러가 받은 기준 동작
    ├── gazebo.json                 Gazebo 기준 리포트와 실측 샘플
    ├── mujoco.json                 동일 파일 5회 재생 리포트
    └── testbed_validation.json     단계별 검증 근거와 통합 재시도 이력
```

- [model.py](mobile_manipulator_set/model.py)는 메쉬 URI를 실행 위치에서 해석하고, D455 하우징 대체 형상 및 양쪽 손가락 패드 이름을 추가한다. Gazebo용 URDF에는 `gz_ros2_control`을 붙이고, 센서 옵션에 따라 RGB-D를 넣는다. 작업대와 40 × 40 × 80 mm 부품을 담은 월드 SDF와 MoveIt의 `arm`·`gripper` SRDF를 생성한다.
- [pick.launch.py](launch/pick.launch.py)는 `/tmp`에 월드와 에셋 링크를 준비한다. Gazebo·브리지·`robot_state_publisher`와 로봇 생성 노드를 띄우고, 생성 성공 후 네 컨트롤러를 올린다. 이후 `move_group`을 시작하며 KDL IK, OMPL RRTConnect, 관절 한계와 컨트롤러 매핑을 설정한다.
- [recorder.py](mobile_manipulator_set/recorder.py)는 시뮬레이션 시간·자세·관절을 기다린 뒤 Gazebo 실측 자세로 직선 주차하고 정착을 확인한다. 작업대·부품을 MoveIt 장면에 넣고 IK/OMPL로 사전 파지 위치에 도달한다. 이후 직교 접근 → 그리퍼 닫기 → 직교 상승 → 유지 순으로 진행한다. 닫기부터 부품과 지정 손가락의 계획상 충돌을 허용한다. 컨트롤러가 수락한 명령을 단계별로 저장하고, 부품·베이스 자세와 접촉을 평가한다.
- [replay.py](mobile_manipulator_set/replay.py)는 같은 충돌 형상과 관절 이름을 MJCF로 옮긴다. 베이스를 기록 자세에 고정하고, 그리퍼 mimic을 등식 제약으로 변환하며, 웨이포인트의 미분 정보에 따라 선형·3차·5차 보간으로 1 ms 물리 스텝에 명령을 준다. 초기 관절 상태부터 재생하므로 주차와 사전 파지 이동은 궤적 파일에 들어가지 않는다.

## 3. 의존성과 인터페이스

이 저장소의 ROS 2 패키지는 `mobile_manipulator_set` 하나다. [package.xml](package.xml) 및 [CMakeLists.txt](CMakeLists.txt)에 ament 빌드·실행 의존성이 선언되어 있다. 필요 환경은 ROS Jazzy, Gazebo Harmonic, ros_gz, gz_ros2_control/controllers, MoveIt 2, Nav2와 `repair_project`의 `repair_common`·`repair_interfaces`다. Nav2 패키지가 없으면 lifecycle manager 단계에서 런치가 실패한다. MuJoCo는 [requirements-mujoco.txt](requirements-mujoco.txt), Gymnasium은 [requirements-learning.txt](requirements-learning.txt)에 분리했다. MuJoCo 궤적 재생은 ROS 없이 가능하다. Isaac은 Isaac Sim 5.1.0 Python 런타임과 `isaacsim.ros2.bridge` extension이 필요하다.

| 목적 | 이름과 계약 |
| --- | --- |
| 시간·상태 | Gazebo `/world/workcell/clock` → ROS `/clock` (`rosgraph_msgs/msg/Clock`). `/joint_states`는 `sensor_msgs/msg/JointState`. |
| 베이스 | `/drive_controller/cmd_vel` (`geometry_msgs/msg/TwistStamped`, 현재 제어 `linear.x`·`angular.z`), `/drive_controller/odom` (`nav_msgs/msg/Odometry`), `odom → chassis_link` TF. 주차 알고리즘은 odom 대신 실측 자세 토픽을 쓴다. |
| Gazebo 실측 | `/model/ridgeback/pose`와 `/model/part/pose` (`tf2_msgs/msg/TFMessage` 형식의 별도 토픽), `/ridgeback/part_contacts` (`ros_gz_interfaces/msg/Contacts`). |
| 계획 | `/compute_ik` (`GetPositionIK`), `/plan_kinematic_path` (`GetMotionPlan`), `/compute_cartesian_path` (`GetCartesianPath`), `/get_planning_scene` 및 `/apply_planning_scene` (`moveit_msgs/srv`). 목표와 장면은 `chassis_link`로 변환하며 TCP는 `gripper_center`다. |
| 실행 | `/arm_controller/follow_joint_trajectory` 및 `/gripper_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`). 팔 6개 `ur_*_joint`, 그리퍼 구동 1개 `gripper_finger_joint`. 정확한 이름과 순서는 [model.py](mobile_manipulator_set/model.py#L5) 및 [controllers.yaml](config/controllers.yaml)에서 확인한다. |
| 카메라 | `camera:=true`일 때 `/ridgeback/d455/image`, `/ridgeback/d455/depth_image` (`sensor_msgs/msg/Image`), `/ridgeback/d455/camera_info` (`CameraInfo`). 광학 프레임 `d455_camera_optical_frame`, 설정 640 × 480·15 Hz. |
| 엔진 간 기록 | `ridgeback.pick.v1`. `base_pose_xyzw`·`part_pose_xyzw`는 월드 좌표의 `[x,y,z,qx,qy,qz,qw]`, `initial_positions_rad`는 관절명별 각도다. `approach → close → lift`의 각 단계에 `joint_names`, 상대 시작 시간 `start_s`, 단계 내부 `time_s`와 위치·속도·가속도 배열을 기록한다. 유지 시작·길이와 `complete`를 저장한다. 두 보고서의 `trajectory_sha256`으로 입력 파일을 대조한다. |
| MuJoCo Python | `Replay.reset(part_offset=...)`, `step()`, `advance_to_correction()`, `observation()`, `set_close_shift(seconds)`, `run()`. 관측은 구동 관절 7개의 위치·속도와 부품-그리퍼 XYZ 차이로 총 17개 값이다. 보정은 접근과 상승 사이 여유 안에서 최대 ±150 ms다. |

### 팀 저장소와 연결할 지점

같은 워크스페이스의 `../repair_project`는 테스트 시작 시 `76cf6d4`, 최종 확인 시 `main` `ff4d13d`다. runtime은 workspace에 설치된 인터페이스를 사용했다. 팀 문서는 [아키텍처](../repair_project/docs/ARCHITECTURE.md), [ROS 인터페이스](../repair_project/docs/INTERFACES.md), [테스트](../repair_project/docs/TESTING.md), [Isaac 씬 실행](../repair_project/isaacpjt/README.md)에서 확인한다.

| 기존 팀 코드 | 연결 시 맞출 사항 |
| --- | --- |
| `repair_navigation`의 `/robotN/move_to` (`MoveTo`) | 현재 팀 `main` 서버는 Nav2 `NavigateToPose` 성공 뒤 Action을 성공 처리하며 정밀 정차 보정은 TODO다. testbed adapter는 별도로 Gazebo 실측 자세로 precision parking을 수행한다. |
| `repair_manipulator`의 `/robotN/pick_place` (`PickPlace`) | 현재 팀 서버는 `arm_cmd`/`arm_result` 문자열 토픽으로 Isaac 프로세스에 명령을 전달한다. testbed adapter는 같은 Action contract를 Gazebo MoveIt으로 실행한다. 두 실행 경로는 별도다. |
| `repair_vision`의 `/vision/detect` (`Detect`) | 현재 팀 서버는 아직 TODO 실패 응답이다. testbed adapter는 Detect contract를 제공하고 ground-truth/RGB-D를 선택한다. RGB-D는 image/depth/CameraInfo와 optical TF로 `robotN/base_link` 자세를 계산한다. |
| Isaac 브리지 | `/robotN/cmd_vel` (`Twist`), `/robotN/joint_command` (`JointState`), `/robotN/joint_states`, `/robotN/odom`, `/robotN/wrist_cam/{rgb,depth,camera_info}`를 쓴다. 최신 팀 TF contract는 `/robotN/tf`이며 frame IDs에는 접두사가 없다. `bridge.py` raw TF graph에는 namespace/topic 지정이 없어 팀 GPU에서 맞춰야 한다. 팔 Action은 `/robotN/arm_cmd`·`/robotN/arm_result` 문자열 계약을 통과한다. |

## 4. 구현 상태

| README 단계 | 현재 구현 | 남은 범위 |
| --- | --- | --- |
| 1. Gazebo·주행 | 직선 주차·D455 회귀, 팔 없는 메카넘 전후/횡/회전, 실제 변위·odom·TF, Nav2 접근과 정밀 주차 | 팀 하드웨어·다중 로봇·센서 localization은 현 검증 범위 밖 |
| 2. MoveIt 2 | 기존 상승 유지, 주차 자세 standalone Pick & Place, 물체 부착·분리, tray 배치, TF frame 입력, Gazebo/RGB-D 입력 구분 | 실물 그리퍼·부품 형상 차이에 대한 튜닝 |
| 3. MuJoCo | 기존 JSON/ROS 없는 재생, 같은 Gazebo 궤적 SHA-256 비교, 상승·양쪽 패드 접촉 확인 | 이동 베이스의 전신 물리 |
| 4. Isaac Sim | Isaac Sim 5.1.0 bridge.py, 팀 YAML/경로 옵션·관절/TCP/optical frame 검사, ROS wheel watchdog | 팀 USD 및 GPU에서 OmniGraph, 카메라, TF/odom, 바퀴·팔·그리퍼, Nav2·MoveIt 확인 대기 |
| 5. 강화학습 | Gymnasium 고정 시드·부품 오차·닫기 시점 조정, 보상/종료, zero-action parity, 동일 시드 기준·보정 평가 | 현재 12개 seed에서 두 정책 모두 6/12. 더 나은 정책을 위한 학습·평가 |
| 6. 관제 | `repair_project` Action/Service·이름 계약을 쓰는 adapter, 진행·오류·cancel/timeout, fake 서버·클라이언트 | 현재 sibling branch는 변경됨. 통합 전 main의 최신 인터페이스 계약 재확인 |
| 7. 통합 | 한 로봇 Nav2→D455 RGB-D→Pick→Place, 새 Gazebo 반복, 인식·파지 실패 및 주차 timeout/cancel, JSON 결과·retry 기록 | Isaac의 동등 통합은 팀 GPU 검증 대기 |

## 5. 실행 명령과 검증 기록

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2 환경을 사용한다. 설치 패키지와 재현 명령은 [README.md](README.md#공통-실행-방법)를 따른다. Nav2 필요 확인은 `ros2 pkg prefix nav2_lifecycle_manager`다.

```bash
# 다른 PC · 전체 의존성이 설치된 워크스페이스
cd ~/3rd_project_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --packages-up-to mobile_manipulator_set
source install/setup.bash
ros2 pkg prefix nav2_lifecycle_manager
ros2 launch mobile_manipulator_set testbed.launch.py --show-args

# 반복 통합 · 작업 디렉터리는 출력 경로를 쓸 수 있는 곳이어야 함
cd ~/3rd_project_ws/src/mobile_manipulator_set
ros2 run mobile_manipulator_set testbed_scenarios repeat runs/nav2-rgbd-01 \
  --nav2 --vision rgbd --scenario normal --seed 200 --repeats 3

# ROS 없이 기준 궤적 재생
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-mujoco.txt
PYTHONPATH=. .venv/bin/python -m mobile_manipulator_set.replay reference/trajectory.json --episodes 5
```

로컬 검증은 `/tmp/mobile-build.sh`로 colcon cwd를 `~/3rd_project_ws`에 두고 build/install/log를 `/tmp/mobile-testbed-build`에 분리해 수행했다. 호스트에 Nav2 deb를 설치하지 않았다. 앞선 환경에서 Nav2 deb를 `/tmp/mobile-nav-deps`로 풀어 둔 사용자 prefix를 `source /tmp/mobile-nav-env.sh`로 추가하고 ROS/workspace overlay를 source해 런치를 올렸다. 이 임시 경로는 다른 PC 재현 방법이 아니므로 다른 PC에는 README의 ROS/Nav2 apt 의존성을 설치한다.

| 근거 | 확인 결과 |
| --- | --- |
| 이전·현재 colcon 기록 | 이전 워크스페이스 `log/build_2026-12-11_00-34-42/`와 현 워크스페이스 `log/build_2026-12-11_12-23-44/` 모두 위 `colcon build` 명령을 기록했고 패키지 종료 코드는 0이다. 현재 패키지 빌드 stderr는 비어 있다. |
| 저장된 Gazebo 기준 결과 | [gazebo.json](reference/gazebo.json) 성공. x 기준 0.5922 m 전진, 유지 구간 1.14 s, 최소 상승 139.23 mm, 양쪽 패드 접촉, 최대 샘플 간격 10 ms, 베이스 최대 평면 이동 약 0.049 mm. 전체 1,006개 실측 샘플이 있다. |
| 저장된 MuJoCo 기준 결과 | [mujoco.json](reference/mujoco.json) 5/5회 성공. 최소 상승 138.24 mm, 전 회 양쪽 패드 접촉, 회당 유지 샘플 1,152개. 같은 시작 상태·무보정 조건의 반복이다. |
| 입력 동일성 | [trajectory.json](reference/trajectory.json) 바이트의 SHA-256은 `f1d89ec760c3a2fed0520011cb7d6920f132624f4b69fa46f9d8691cb0c27c5e`로 두 리포트와 일치한다. |
| D455 기존 기록 | README에 640 × 480 RGB·깊이·카메라 정보 수신과 광학 프레임 검증이 기록되어 있다. 이번 확인은 센서 옵션에 따른 URDF·월드 생성까지 진행했다. |
| 기존 Nav2 실측자세 | Ground-truth 단독 통합은 접근·정밀 주차·배치 성공, 오차 9.30 mm·0.25 mm. D455 인식 통합과 별도 결과다. |
| D455 팔 단독 | RGB `rgb8`, 깊이 `32FC1`, 640 × 480·CameraInfo와 optical TF로 RGB-D 추정(`robot1/base_link`) 후 pick/place 성공. |
| Nav2 + D455 RGB-D | 최종 동일 코드로 새 Gazebo 세션 3회 성공. seed 200/201/202, 각각 297.61/277.20/349.48 s, 주차 오차 11.84/10.87/10.91 mm, 배치 오차 0.257/0.658/0.344 mm. 모든 회차 Nav2 접근→정밀 주차→정지→D455 RGB-D Detect (`robot1/base_link`)→Pick→Place, `drive_stopped=true`, 0 robot/bench·unexpected part contact, no drop. seed 201 첫 파지 실패는 새 세션 재시도로 성공. 상세 수치·detect pose·단계·retry는 [testbed_validation.json](reference/testbed_validation.json)에, 원시 로그는 `runs/nav2-rgbd-05` 및 `runs/nav2-rgbd-06`에 있다. |
| 보존한 실패 및 수정 | `runs/nav2-rgbd-01-nav2-missing`은 Nav2 런타임 누락. `runs/nav2-rgbd-01` seed 201은 이전 기준에서 `drive_stopped=false`였으나 성공 처리되어 실행기의 합격 검사를 고쳤다. 팔 준비 상태 누락에는 30초 대기와 필드별 진단, 저속 Gazebo pick에는 arm deadline 210초/client 240초, 주행 정지에는 6초 관측을 추가했다. RGB-depth 시간 동기 범위를 80 ms로 조정하고 진단 카운터를 추가했다. `runs/nav2-rgbd-02`~`04`의 실패 회차와 재시도 로그를 모두 유지했다. |
| 빌드·정적 확인 | 임시 overlay colcon 종료 코드 0, Python AST/compile, 런치 XML·설정 및 `git diff --check` 통과. |
| Gymnasium | 12개 고정 seed에서 baseline·휴리스틱 보정 모두 6/12. zero-action은 기준 재생과 일치. |
| Isaac Sim | 기존 YAML/경로 fixture, ROS-side wheel 명령·watchdog 시험. 실제 팀 USD/GPU 시뮬레이션·OmniGraph 검증은 대기. |
| 이번 Gazebo 재실행 | 현재 설치 오버레이에서 기본 headless 런치와 `record_pick` 종료 코드 0. x 기준 0.5922 m 전진, 최소 상승 139.20 mm, 유지 1.14 s, 양쪽 패드 접촉, 샘플 간격 최대 10 ms, 평면 이동 최대 약 0.054 mm. 출력은 `/tmp/mobile-handoff-gazebo.Q5mivC/run/`에 보관했다. 기본 홈의 ROS 로그 및 컨트롤러 락 경로는 샌드박스에서 쓰기 제한이 있어 `ROS_HOME`과 `ROS_LOG_DIR`를 임시 디렉터리로 지정했다. |
| MuJoCo 정책 비교 | Gymnasium seed 100–111에서 baseline과 보정 heuristic을 동일 조건으로 실행해 두 정책 모두 6/12 성공. zero-action 기준 replay parity 통과. |

Nav2+D455의 `passed`는 각 동작 성공, Nav2 staging과 precision parking 이벤트, 위치·각도 허용 범위, `drive_stopped=true`, RGB-D frame, Pick·Place, 낙하 없음, 접촉 0을 확인한다. 기록된 접촉은 파트 접촉/작업대 충돌 경로에서 수집하며 모든 가능한 mesh 간섭 검사를 뜻하지는 않는다. 원시 attempt 로그는 각 `runs/` 폴더에 둔다. 반복기는 실패한 세션 디렉터리를 보존하고 새 ROS domain/Gazebo partition으로 최대 1회 재시도한다.

## 6. 남은 검증과 알려진 범위

1. **Isaac Sim 실기 검증.** 팀 GPU에서 Isaac Sim 5.1.0과 팀 USD를 준비한다. YAML 상대 에셋 경로는 `repair_project/isaacpjt/repair_shop/assets/shop.usd`와 `assets/robot.usd`를 가리킨다. 브리지 기본 prim과 토픽 확인, `/robotN/tf`·odom·clock, D455 정합, wheel watchdog, 팔/그리퍼, Nav2·MoveIt adapter, 최종 통합 순서는 [README Isaac 절](README.md#isaac-sim-51--팀-gpu)에 있다. `bridge.py` 자체는 USD 아래 공통 관절명, `chassis_link`, `gripper_center`, `d455_camera_optical_frame`을 검사한다.
2. **Gazebo 전용 연결 지점.** 현재 정밀 주차는 `/model/ridgeback/pose`를 입력으로 한다. Isaac 연결 시 team map/localization 또는 ground-truth odom을 써야 한다. Gazebo D455는 `/ridgeback/d455/{image,depth_image,camera_info}`이며 Isaac은 `/robotN/wrist_cam/{rgb,depth,camera_info}`다. `Recorder`는 Gazebo의 `FollowJointTrajectory` 액션을 직접 호출하지만 Isaac bridge는 `JointState` 명령을 받는다. 토픽 remap·trajectory controller adapter가 있어야 Isaac에서 공통 MoveIt 통합이 가능하다. `reference/trajectory.json`은 Gazebo 측 기록이고 `replay.py`는 MuJoCo 전용이다.
3. **Nav2 씬 범위.** 현재 map→odom은 스폰 위치 기반 초기 정렬이며 AMCL, 실센서 위치 추정, 장애물 회피, 다중 로봇 traffic, 반복 주행에 대한 동역학 변동 검증은 하지 않았다. 보고된 접촉 카운터는 구현된 collision/contact 토픽에 들어온 접촉만 포함한다.
4. **D455 추정 범위.** 검출기는 부품의 주황색 pixel과 정렬된 RGB/depth, optical TF를 쓰고, 작업대 지지면 높이와 정렬된 사각 부품을 가정한다. 운용 물체 변화나 분할 성능/조명 robust 평가가 필요하다. 현재 기준·보정 RL 정책은 12 seed에서 성공률을 높이지 못했다.
5. **Git 공유 상태.** GPU PC는 mobile의 `verify/gpu-workstation`과 `repair_project`의 `ff4d13d`를 같은 워크스페이스에 체크아웃해 시험한다. 기록된 시뮬레이션의 Git 상태는 위 표와 JSON에서 확인한다. 팀 배포와 `repair.repos` 등록은 GPU PC 검증 결과를 확인한 뒤 진행한다.
