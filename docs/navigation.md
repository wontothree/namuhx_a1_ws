# A1 내비게이션 분리와 실행

[PR #3 후속 요청](https://github.com/wontothree/namuhx_a1_ws/pull/3#issuecomment-8171863190)의 필수 범위는 `self_drive_sim` 없이 동작하는 시뮬레이션과 독립된 `navigation_manager`다. RViz는 선택 사항이다. 기존 Viser 대시보드의 실시간 MPPI와 기록 재생도 유지한다.

## 실행 순서

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 기준이다. [의존성 설치](../src/namuhx_a1_gazebo/small_house/README.md)를 먼저 진행한다. RViz를 쓸 환경에만 `ros-jazzy-rviz2`와 `ros-jazzy-nav2-rviz-plugins`가 필요하다. 기존 설치 경로의 낡은 모듈이 섞이지 않게 처음 검증할 때는 새 작업 공간을 쓴다.

```bash
source /opt/ros/jazzy/setup.bash
./a1 setup
source install/setup.bash
ros2 launch namuhx_a1_gazebo nav2_launch_small_house.py
```

기본값은 Small House, Viser와 희소 MPPI 출력이다. [주행 화면](http://127.0.0.1:8810/mission)에서 목표 변경과 정지, 기록 재생을 할 수 있다. `viewer:=false`는 Nav2와 임무 관리를 유지한다. `mppi_traces:=auto`는 뷰어 설정을 따른다. 예를 들어 `viewer:=false mppi_traces:=true`로 시작해 나중에 RViz를 연결할 수 있다. `map:=circle_track`은 설치한 트랙을 고르고 `map:=small_house`는 기존 `A1_MAP_DIR`을 무시한다. 통합 실행과 아래 분리 실행은 각각 별개의 실행 방법이다.

### 분리 실행

모든 터미널에서 아래 환경을 맞춘다. 비어 있는 도메인을 사용한다. `A1_HOUSE_DIR`을 직접 지정했다면 `setup` 시점부터 같은 경로를 유지한다. 기본 경로는 아래와 같이 설치 위치에 따라 결정된다.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="a1-small-house-$ROS_DOMAIN_ID" GZ_IP=127.0.0.1
share="$(ros2 pkg prefix --share namuhx_a1_gazebo)"
key="$(printf %s "$share/small_house" | sha256sum | cut -c1-16)"
state="${A1_STATE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/namuhx_a1_gazebo/$key}"
map_yaml="${A1_HOUSE_DIR:-$state/assets/small_house}/maps/home2.yaml"
test -r "$map_yaml"
```

각 명령은 별도 터미널에서 실행한다. 트랙을 사용하려면 첫 명령에 `map:=circle_track`을 더하고 두 번째 명령에서 `map_yaml`을 `$share/tracks/circle_track/maps/home2.yaml`로 바꾼다.

```bash
# 1. Gazebo, 브리지, 로봇 상태 발행기만 시작
ros2 launch namuhx_a1_gazebo small_house_sim.launch.py

# 2. 맵과 ROS 센서에 연결
ros2 launch navigation_manager navigation.launch.py map_yaml:="$map_yaml" mppi_traces:=true

# 3. 상태 확인 후 필요한 뷰어만 선택
ros2 run navigation_manager health --timeout 90
ros2 launch a1_visualization rviz.launch.py

# 4. Gazebo 장면을 이용하는 Viser를 원할 때
ros2 launch a1_visualization viser.launch.py port:=8810
```

독립 뷰어를 닫아도 주행은 유지된다. 통합 실행에서는 감독 프로세스가 자식 프로세스를 관리하므로 개별 프로세스 종료 검증은 분리 실행에서 한다. 독립 Viser는 Gazebo의 월드 이름과 파티션이 일치해야 한다. `world` 기본값은 `default`다. 상부 카메라는 별도 `./a1 house --stage robot --camera`로 첫 명령을 대체해 활성화할 수 있다.

`navigation.launch.py`는 설치된 다섯 YAML을 합치며 `map_yaml`은 필수다. `use_sim_time` 기본값은 true다. `nav_server_timeout_ms`는 양의 정수로 지정한다. `run_dir`을 전달하면 지정한 기존 디렉터리에 `nav2.yaml`을 새로 만든다. 생략하면 실행별 임시 파일을 쓰고 정상 종료 시 정리한다. 통합 실행의 `run_dir`은 감독 프로세스가 새 디렉터리를 만든다. `health`는 시뮬레이션용으로 `/clock`을 요구한다.

## 기준선과 이전 방식

비교 기준은 `main@2ff97b4`와 `test@c987bb4`의 같은 Git 트리 `e1af5aa7d0fa18d545ea8042dc0e9055ae0bd9d4`다. 두 브랜치에 모두 `self_drive_sim`(S)과 `namuhx_a1_gazebo`(G)가 있고 `navigation_manager`(N)는 없다. 시각화 패키지 이름은 `a1_visualization`(V)으로 정했다.

S의 추적 파일은 119개, G는 130개다. 내부 모듈 디렉터리 이름을 맞춰 대응시킨 115개 중 패키지명과 CRLF를 정규화하면 101개가 동일하다. 루트 resource 마커 두 개는 각 패키지 고유 경로로 셌다. 차이가 있는 14개는 `setup.py`, `package.xml`, Small House launch와 `prepare.py`, 임무 화면 3개, Viser 3개, Small House README와 배포 목록, 대시보드와 패키지 테스트다. G가 트랙과 MPPI 진단을 더 갖고 있어 G를 기준으로 삼는다.

| 기존 파일 | 처리와 목적지 |
|---|---|
| S `README.md`, `requirements.txt`, `resource/self_drive_sim` | 기존 모드 설명은 현행 문서에 반영한다. NumPy 1.26.4는 Small House 잠금 목록과 일치한다. lxml 6.0.0 핀과 S 마커는 가져오지 않는다. |
| S `test/test_nav2_workspace.py` | G `test/test_nav2_workspace.py`에 실행 파일, 모델, 배포 경로, 워크스페이스 밖 도움말 검사를 이식한다. 두 트리에 없는 map0–3 및 `test_launch_all.py` 단언은 현존하는 launch와 트랙 검사로 교체한다. |
| S/G `setup.py`, `setup.cfg`, `package.xml` | 공통 `train/test/debug/actor_collision/nav2`와 G의 `gz_spawner`를 유지한다. S의 상위 `agent/*`·`worlds/*` glob에는 추적 파일이 없다. G는 트랙 생성기·정의·월드·지도·경로와 자체 지원 파일을 설치한다. V의 정적 파일은 V에서 설치한다. |
| G `launch/sim.launch.py`, `launch/a1_single.rviz`, `gz_spawner.py` | 기존 실험용 최소 시뮬레이션과 `/robot_0/...`용 설정을 보존한다. `gz_spawner`는 기존 출력용 진입점이다. 실제 최소 시뮬레이션은 `ros_gz_sim create`를 사용한다. |
| G `nav2.py`, `launch/nav2_launch_small_house.py`, `simulation/small_house/{bringup,run,prepare}.py` | 기존 CLI·launch를 유지하고 `small_house_sim.launch.py`를 추가한다. 월드 선택과 Gazebo 준비는 G, Nav2 파라미터와 임무 시작은 N이 담당한다. |
| G `agent/nav2/{localization/amcl,navigation/planning,navigation/behavior,perception/costmaps,control/velocity}.yaml` | N `config/` 아래에 같은 상대 경로로 옮긴다. NavFn A*, MPPI, costmap, 속도 제한과 충돌 감시 수치는 유지한다. |
| G `agent/nav2/navigation/{config.py,navigation.launch.py,mission/*}` | N `navigation_manager/config.py`, `launch/navigation.launch.py`, `src/mission/{node,policy}.cc`, `include/navigation_manager/policy.hpp`, `test/policy_test.cc`로 분리한다. |
| G `agent/nav2/perception/sensors.py`, `evaluation/health.py` | 센서 시간·규격과 준비 검사는 N `sensors.py`·`health.py`, 카메라·URDF 변환은 G `simulation/small_house/sensors.py`로 나눈다. `verify*.py`는 G에 둔다. |
| G `agent/nav2/control/watchdog/drive_guard.cc`, `pedestrian.*` | Gazebo 전용 가드는 G `simulation/small_house/plugins/`로 보낸다. 보행자와 함께 G의 CMake가 빌드한다. |
| G `agent/{agent,autonomous_navigator,go_to_goal_controller,local_costmap_generator,map,monte_carlo_localizer,mppi,reference_waypoints}.py` | N `navigation_manager/legacy/`로 옮긴다. `interfaces.py`는 N 최상위로 옮기고 `MapInfo`는 구조로 정의한다. G의 `train.py`·`test.py`·`simulation/gazebo_env.py`가 새 경로를 사용한다. |
| G `tracks/follow_centerline.py` | 위치 추정과 `FollowPath` 전송은 N `centerline.py`, 트랙 형상·접촉·정답 위치·CSV 평가는 G에 둔다. |
| G `visualization/` | V `a1_visualization/`에 `viser_*.py`, `viewer.py`, `lab_bridge.py`, `record_preview.py`, `mission_board/*`, `viewer/*`, `mppi.py`를 옮긴다. Gazebo 장면과 동적 자세는 `adapters/gazebo_scene.py`, ROS 관측은 `ros_telemetry.py`로 나눈다. |
| G `small_house/{CMakeLists.txt,a1,deploy/package.py,deploy/source-files.txt,tests/*}`, 루트 `a1` | 루트에서 모델·G·N·V를 빌드한다. 배포판은 N 소스와 설정, Viser 파일, 검증 자산을 포함해 대상에서 다시 빌드한다. 독립 RViz launch는 ROS 워크스페이스에서 쓴다. |

두 원본 `package.xml`은 Classic의 `gazebo_ros_pkgs`와 `gazebo_ros`를 선언하지만 Small House 실행에는 Harmonic과 `ros_gz`, Nav2가 필요하다. G는 시뮬레이터와 메시지, N은 `ament_cmake_python`·C++17·`nlohmann_json`·Nav2·TF·ROS 액션, V는 RViz와 ROS 관측을 담당한다. Viser의 Python 의존성은 기존 해시 잠금 가상환경을 쓴다. G의 호환 실행과 훈련 모드는 N을, 대시보드는 V도 필요로 하므로 전체 실행은 루트 빌드를 쓴다. 시뮬레이션 단독 경로에서 N과 V를 불러오지 않는다.

## ROS 계약

| 소유자 | 인터페이스 | 조건 |
|---|---|---|
| 시뮬레이터 | `/clock` · `rosgraph_msgs/Clock`, `/odom` · `nav_msgs/Odometry`, `/joint_states` · `sensor_msgs/JointState` | 공통 시뮬레이션 시각, `odom → base_link`의 단일 발행자. `robot_state_publisher`가 센서 고정 TF를 제공한다. |
| 시뮬레이터 | `/scan_front`, `/scan_back` · `sensor_msgs/LaserScan` | 각 241개 거리, SensorData QoS, 프레임 `base_sensor_lidar_front/back`. 상태 검사는 시계와 300 ms 이내이고 유효 거리 표본이 있는지 본다. |
| N | `/map` · `nav_msgs/OccupancyGrid`, `/amcl_pose` · `geometry_msgs/PoseWithCovarianceStamped`, `/particle_cloud` · `nav2_msgs/ParticleCloud` | AMCL은 앞 스캔으로 `map → odom`을 발행한다. 두 스캔을 costmap과 충돌 감시에 쓴다. 지도와 AMCL 자세는 늦게 접속하는 뷰어가 transient local로 받는다. |
| 임무 관리자 | `/goal_pose` · `geometry_msgs/PoseStamped` → `/navigate_to_pose` · `nav2_msgs/action/NavigateToPose` | 유한한 `map` 좌표의 x, y만 받는다. 임무 관리자만 구독하며 BT 입력은 `/bt_navigator/goal_pose`로 변경한다. 취소 확인 전에는 최신 목표만 대기시킨다. |
| 임무 관리자 | `/a1/mission/stop` · `std_srvs/srv/Trigger`, `/a1/mission/status` · `std_msgs/String` | 상태는 JSON `state,busy,target,detail`을 유지한다. 정지 서비스 응답 후 실제 정지는 `stopped`와 odometry로 확인한다. 목표·상태는 reliable depth 10이다. |
| N | `/cmd_vel_nav → /cmd_vel_smoothed → /cmd_vel` · `geometry_msgs/Twist` | 제어기·복구 행동, 속도 평활기, 충돌 감시기 순서다. 최종 발행자는 충돌 감시기 하나다. G는 500 ms 명령 만료 시 정지시킨다. |
| 관측 | `/plan`, `/optimal_trajectory` · `nav_msgs/Path`, `/trajectories` · `visualization_msgs/MarkerArray` | RViz는 실시간 관측과 `/goal_pose` 도구를 제공한다. Viser가 후보와 같은 주기의 최적 마커로 예측 기록을 만든다. |
| 평가 | `/a1/evaluation_pose` · `geometry_msgs/PoseStamped`, 접촉 정보 | G 평가 전용이다. 최소 `sim.launch.py`의 `/ground_truth`는 `nav_msgs/Odometry`이며 N에 주입하지 않는다. |

`mppi_control`은 별도의 실험이다. 자체 `/cmd_vel`과 `map → odom`을 발행하므로 같은 그래프에서 Nav2와 같이 실행하지 않는다. 중앙선 시험도 `/follow_path`를 단독으로 쓰며 수동 목표와 병행하지 않는다.

## MPPI와 기록 재생

MPPI는 1,800개 후보와 80단계, 0.05초 간격을 사용한다. 표시가 필요할 때 시작 전에 `FollowPath.visualize`와 샘플 간격 100·8을 적용한다. 후보 18개에 각 10점, 최적 경로 80점이다. 뷰어는 시작할 때 설정 서비스가 늦으면 읽기를 재시도한다. 레이어 변경과 기록 재생은 제어기 설정을 쓰지 않는다. 명시적인 기존 `viewer --mppi-traces` 모드는 종료할 때 자신이 바꾼 값 중 사용자가 다시 수정하지 않은 값만 돌려놓는다.

`GET /api/mppi?since=...`는 증분 프레임을 반환한다. `base_link` 기준 전방 x, 좌측 y를 mm로 저장한다. 최근 80프레임을 메모리에 보관하며 새 임무나 1.5초 초과 수신 공백 뒤에 초기화한다. 재생과 슬라이더는 브라우저의 복사본만 조작한다. 실제 주행은 계속되며 자동을 누르면 최신 상태로 복귀한다. 정차 시 가장 긴 예측을 고른다. 장기 저장과 rosbag 재생은 이 기능의 범위 밖이다.

## 검증과 호환성

```bash
./a1 doctor
./a1 test
./a1 test-ros
node --test src/namuhx_a1_gazebo/small_house/tests/check_*.cjs
python3 -m pytest -q src/navigation_manager/test/test_navigation.py src/a1_visualization/test src/namuhx_a1_gazebo/test/test_nav2_workspace.py
python3 src/namuhx_a1_gazebo/tracks/make_tracks.py --check
colcon test --packages-select navigation_manager a1_visualization namuhx_a1_gazebo
colcon test-result --verbose
./a1 package
```

- 새 시뮬레이션만 시작한 직후 `/cmd_vel` 발행자와 임무 상태 발행자는 0개다. N을 연결한 다음 `ros2 topic info -v /cmd_vel`과 `ros2 topic info -v /goal_pose`에서 최종 속도 발행자와 수동 목표 구독자가 각각 하나인지 확인한다.
- 모의 액션에서 늦은 승인, 취소 실패, 결과 유실, 정지 중 재이동 및 잘못된 프레임을 확인한다. 분리 실행에서는 Viser와 RViz 종료 후 `health`가 성공해야 한다.
- 다른 장치와 격리된 새 Small House에서만 `./a1 acceptance --output "$PWD/acceptance-$(date +%s).json"`을 실행한다. 주행 중 정지, 목표 교체, 무접촉, 정착 시간 0.8초 이상, 도착 오차 0.30 m 미만, 정지 시 선속도 절댓값 0.02 m/s 미만과 각속도 절댓값 0.05 rad/s 미만을 확인한다.
- `circle_track`에서 지도가 실제로 전환되는지 확인한다. 중앙선 두 바퀴는 별도 성능 시험이며 기본 비용에서 첫 장애물 정체가 알려져 있다. [기존 트랙 설명](../src/namuhx_a1_gazebo/tracks/README.md)을 따른다.
- `self_drive_sim`은 유지한다. 기존 `ros2 run self_drive_sim ...`에는 해당 패키지 설치가 필요하다. 기존 G 내부 Python import 경로를 쓰던 외부 사용자는 표의 새 경로로 옮겨야 한다. `actor_collision`은 Classic `gazebo_msgs`가 필요하다. map0–3 자산과 외부 의존 사용자를 확인하고, S 없이 설치·실행·배포가 검증된 뒤 삭제 여부를 별도 검토한다.

## MuJoCo 재사용 범위

N은 맵 YAML, 센서, 제어, 시계 및 TF만 받는다. 별도 MuJoCo 어댑터가 `/cmd_vel`의 m/s와 rad/s를 해당 모델 반경과 윤거로 좌우 바퀴 목표 rad/s로 변환하고, 측정 바퀴 속도로 odometry를 적분하게 한다. 시간 재설정 시 버퍼와 명령을 비우고 500 ms 명령 만료를 재현한다. 실제 형상의 전후 라이다와 각 고정 TF를 만들거나 단일 스캔용 AMCL·costmap·충돌 감시·상태 검사 프로필을 함께 설계한다. 단일 스캔을 두 센서로 복제하지 않는다. 정답 자세는 평가 전용으로 분리한다.

시작 단계는 직진·회전의 방향과 단위, 시각·TF, 장애물 감지와 정지 검증이다. 이후 같은 맵과 목표로 도착 오차와 접촉을 비교한다. RViz와 N은 이 계약으로 재사용할 수 있다. Viser의 장면·동적 자세·보행자는 Gazebo 의존성이 있어 별도 공급자가 필요하다. 이 변경에는 MuJoCo 브리지 구현과 실험 결과가 포함되지 않는다.
