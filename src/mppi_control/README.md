# mppi_control

A* 없이 트랙의 중앙선을 따라가는 샘플링 기반 제어기. MPPI, SVG-MPPI, DIAL-MPC를 같은 조건에서 비교한다. 시뮬레이션과는 토픽으로만 연결한다.

```text
/ground_truth, /scan_front, /scan_back  →  mppi_node (10 Hz)  →  /cmd_vel
```

## 실행

```bash
ros2 launch namuhx_a1_gazebo sim.launch.py map:=circle_track    # 터미널 A
ros2 launch mppi_control mppi.launch.py map:=circle_track algorithm:=svg_mppi    # 터미널 B
```

`algorithm`은 `mppi`, `svg_mppi`, `dial_mpc` 중에 고른다. 생략하면 `config/mppi.yaml`의 값을 쓴다.

한 바퀴마다 시간, 중앙선 오차, 몸체와 장애물 사이의 최소 거리를 출력한다. `Ctrl+C`를 누르면 A1을 세우고 끝난다.

## RViz로 과정 보기

```bash
ros2 launch mppi_control mppi.launch.py map:=circle_track rviz:=true
```

| RViz 항목 | 토픽 | 내용 |
|---|---|---|
| 1. Local costmap | `/mppi/local_costmap` | 라이다로 만든 장애물 지도. 분홍은 충돌, 파랑으로 갈수록 여유 |
| 2. Centerline | `/mppi/reference` | 따라갈 중앙선 (회색) |
| 3. Path window in use | `/mppi/window` | 지금 비용 계산에 쓰는 구간 (주황) |
| 4. Samples | `/mppi/samples` | 샘플 80개 (파랑: 안전, 빨강: 충돌), 가중치 상위 10개 (초록), 수치. 갈색은 SVG-MPPI의 가이드 입자 또는 DIAL-MPC의 단계별 계획 |
| 5. Chosen plan | `/mppi/plan` | 가중 평균으로 나온 최종 궤적 (보라) |

`effective`는 가중 평균에 실제로 기여한 샘플 수다. 보고 있지 않은 토픽은 계산하지 않는다.

## 알고리즘

| 이름 | 방법 | 출처 |
|---|---|---|
| `mppi` | 이전 해 주변에서 한 번 샘플링하고 가중 평균 | |
| `svg_mppi` | 가이드 입자로 mode 하나를 고르고, 그 주변에서 MPPI | [논문](https://arxiv.org/abs/2309.11040), [코드](https://github.com/kohonda/proj-svg_mppi) |
| `dial_mpc` | 스플라인으로 매끄럽게 샘플링하고, 노이즈를 줄이며 여러 번 반복 | [논문](https://arxiv.org/abs/2409.15610), [코드](https://github.com/LeCAR-Lab/dial-mpc) |

비용, 장애물 지도, 총 샘플 수(`samples`), `temperature`, 노이즈 크기는 모두 같은 값을 쓴다.

원저자 코드와 다른 점:

- **공통:** 원래 SVG-MPPI는 조향각, DIAL-MPC는 로봇 관절을 제어한다. 여기서는 선속도와 각속도를 제어한다.
- **SVG-MPPI:** 유도 비용을 더하는 대신 그것과 같은 분포에서 직접 샘플링한다. 이전 해도 mode 후보에 넣는다. 입자의 이동량은 노이즈 크기에 비례하게 했다.
- **DIAL-MPC:** 비용을 표준편차로 나누지 않고 다른 알고리즘과 같은 `temperature`를 쓴다. 첫 제어 입력도 최적화한다.

## 파일

| 파일 | 내용 |
|---|---|
| `mppi_control/algorithms/mppi.py` | MPPI와 공통 부분 (샘플링, 가중 평균, 운동 모델). ROS 없음 |
| `mppi_control/algorithms/svg_mppi.py` | SVG-MPPI. ROS 없음 |
| `mppi_control/algorithms/dial_mpc.py` | DIAL-MPC. ROS 없음 |
| `mppi_control/algorithms/__init__.py` | 알고리즘 이름 등록 |
| `mppi_control/costs.py` | 경로와 장애물 비용, 거리 지도. ROS 없음 |
| `mppi_control/node.py` | 토픽을 읽고 `/cmd_vel`을 보내는 ROS 노드 |
| `mppi_control/visualization.py` | RViz용 토픽. 제어에는 영향 없음 |
| `config/mppi.yaml` | 공통 설정과 알고리즘별 설정 |
| `test/test_mppi.py` | ROS 없이 도는 시험 (`python3 -m pytest test`) |

## 알고리즘 추가

`algorithms/my_mpc.py`를 만들어 `MPPI`를 상속하고 `plan()`을 쓴 다음, `algorithms/__init__.py`의 `ALGORITHMS`에 등록한다. `OPTIONS`에 적은 값은 설정 파일의 `<이름>.<옵션>`으로 바꿀 수 있다.

```python
from mppi_control.algorithms.mppi import MPPI


class MyMPC(MPPI):
    OPTIONS = {'scale': 2.0}

    def plan(self, state, cost):
        controls = self.sample(self.nominal, self.options.scale * self.std, self.samples)
        return self.average(state, cost, controls)
```
