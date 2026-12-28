# 주행 시험용 맵

폴더 하나가 맵 하나다. `track.yaml`만 직접 쓰고, Gazebo 월드와 Nav2 지도는 `make_tracks.py`가 만든다.

```text
tracks/
├── README.md
├── make_tracks.py                  # 모든 맵이 함께 쓰는 생성기
├── follow_centerline.py            # A* 없이 중앙선만 추종하는 MPPI 시험
└── circle_track/
    ├── track.yaml                  # 맵 정의 (직접 수정하는 파일)
    ├── worlds/small_house.world    # 생성됨
    ├── maps/home2.pgm, home2.yaml  # 생성됨
    └── paths/centerline.csv        # 생성됨 (x, y, yaw)
```

`small_house.world`와 `home2.*`는 실행 코드가 찾는 고정 이름이다. 맵은 폴더 이름으로 구분한다.

## 맵 목록

| 폴더 | 내용 |
|---|---|
| `circle_track` | 폭 2 m 원형 트랙. 중앙선에 원기둥 5개 |

## 실행

작업 공간 루트에서 실행한다. `A1_MAP_DIR`을 해제하면 Small House로 돌아간다.

```bash
export A1_MAP_DIR="$PWD/src/namuhx_a1_gazebo/tracks/circle_track"
ros2 launch namuhx_a1_gazebo nav2_launch_small_house.py
```

## MPPI만 시험 (A* 없음)

시뮬레이션을 켠 뒤 새 터미널에서 실행한다. 중앙선을 `/follow_path`로 직접 보내므로 경로 계획기를 쓰지 않는다.
실행 중에는 웹 화면에서 목표를 클릭하지 않는다.

```bash
python3 src/namuhx_a1_gazebo/tracks/follow_centerline.py circle_track --laps 2 --csv run.csv
```

기본 MPPI 설정은 첫 장애물 앞에서 멈춘다. 아래처럼 경로 진행 비용을 올리면 장애물을 돌아간다. 이 값은 시뮬레이션을 다시 켜면 초기화된다.

```bash
ros2 param set /controller_server FollowPath.PathFollowCritic.cost_weight 15.0
```

## 맵 추가

1. `tracks/<새 이름>/track.yaml`을 만든다.
2. `python3 make_tracks.py <새 이름>`을 실행한다.
3. 위 맵 목록에 한 줄을 추가하고, 생성된 파일까지 커밋한다.

예: 가운데에 틈이 있는 벽을 통과하는 방

```yaml
description: 폭 0.8 m 틈 통과
shapes:
  - {type: box, name: bottom, center: [1.5, -1.5], size: [5.0, 0.1]}
  - {type: box, name: top,    center: [1.5, 1.5],  size: [5.0, 0.1]}
  - {type: box, name: left,   center: [-1.0, 0],   size: [0.1, 3.1]}
  - {type: box, name: right,  center: [4.0, 0],    size: [0.1, 3.1]}
  - {type: box, name: gate_a, center: [1.5, 0.95],  size: [0.1, 1.1], color: orange}
  - {type: box, name: gate_b, center: [1.5, -0.95], size: [0.1, 1.1], color: orange}
```

## track.yaml

길이는 m, 각도는 도 단위다. A1은 항상 (0, 0)에서 +x를 보고 출발한다.

| type | 필수 | 선택 |
|---|---|---|
| `box` | `center`, `size: [x, y]` | `yaw_deg` |
| `cylinder` | `center`, `radius` | |
| `ring` (원형 벽) | `center`, `radius` (안쪽 면) | `thickness` (0.1) |
| `cylinder_circle` (원 위의 원기둥들) | `center`, `circle_radius`, `count`, `radius` | `start_deg` (0) |

기준 경로 `centerline`은 선택 항목이며 닫힌 경로다. 원은 반시계 방향으로 돈다.

```yaml
centerline: {center: [0, 2.5], radius: 2.5}            # 원
centerline: {points: [[0, 0], [4, 0], [4, 3], [0, 3]]}  # 꼭짓점을 적은 순서대로 잇는다
```

모든 도형에 쓰는 선택 항목:

| 항목 | 기본값 | 뜻 |
|---|---|---|
| `name` | type 이름 | 맵 안에서 겹치면 안 된다 |
| `height` | 0.5 | 높이 |
| `color` | gray | gray, orange, blue, green |
| `mapped` | true | false면 Nav2 지도에서 빠지고 라이다로만 보인다 |

다음 경우에는 파일을 만들지 않고 오류를 낸다.

- 벽이 닫혀 있지 않다.
- 도형이 출발점에서 0.35 m 안에 있다.
- 벽 두께가 0.1 m보다 얇다.

통로가 A1(폭 0.4 m)이 지날 만큼 넓은지는 검사하지 않는다. 새 도형이 필요하면 `make_tracks.py`에 클래스 하나를 쓰고 `SHAPES`에 등록한다.

`python3 make_tracks.py --check`는 `track.yaml`을 고치고 다시 생성하지 않은 맵을 찾는다.
