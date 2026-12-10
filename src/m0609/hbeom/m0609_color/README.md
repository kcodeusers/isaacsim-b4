# m0609_color — 손목 카메라 색 감지 노드 (PC B)

Isaac Sim(PC A)의 손목 카메라 영상을 받아 큐브 색을 판단하고, 결과 id를 Isaac으로 돌려보냅니다.

## 인터페이스 (PC A · PC B 공통 약속)

| 항목 | 값 |
|---|---|
| 영상 (PC A → PC B) | `/rgb`, `sensor_msgs/msg/Image`, rgb8 |
| 결과 (PC B → PC A) | `/color_id`, `std_msgs/msg/Int32` |
| 값 | `1` 파랑, `2` 초록, `0` 못 찾음 (받는 쪽은 0 무시) |
| ROS 환경 | `ROS_DOMAIN_ID=151`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` |
| 구독 QoS | best effort (`qos_profile_sensor_data`): 발행 쪽이 reliable이든 best effort든 받음 |

## 빌드 · 실행

```bash
cd ~/cobot3_ws
colcon build --packages-select m0609_color
source install/setup.bash

export ROS_DOMAIN_ID=151
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER

ros2 run m0609_color m0609_color_detector --ros-args -p show:=true
```

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `image_topic` | `rgb` | 구독할 영상 토픽 |
| `result_topic` | `color_id` | 발행할 결과 토픽 |
| `min_area` | `1500` | 이보다 작은 색 덩어리(픽셀)는 무시 |
| `roi` | `0.8` | 영상 가운데 몇 %만 볼지 |
| `show` | `false` | 영상과 감지 결과 창 띄우기 |

## 판별 방법

![처리 흐름](docs/flowchart.png)

세부 흐름(분기·파라미터 포함): [docs/flowchart_detail.png](docs/flowchart_detail.png)
원본은 같은 폴더의 `.dot` 파일 (수정 후 `dot -Tpng -Gdpi=140 docs/flowchart.dot -o docs/flowchart.png`)

일반 비전(OpenCV HSV)으로 충분한 문제라 AI 모델은 쓰지 않습니다.

1. HSV로 바꿔 파랑(H 100~130)과 초록(H 40~85) 범위를 뽑습니다.
2. 열기 연산으로 잡음을 지우고, 색마다 **가장 큰 덩어리 하나의 면적**을 구합니다.
3. 더 큰 쪽이 `min_area` 이상이면 그 색, 아니면 0입니다.

## 트러블슈팅

| 문제 | 원인 | 해결 |
|---|---|---|
| 다른 노트북의 영상이 안 들어옴 | `.bashrc`의 Fast DDS 화이트리스트가 유선(10.10.0.x)만 허용 | `unset FASTRTPS_DEFAULT_PROFILES_FILE` |
| 초록 큐브를 계속 파랑으로 판단 | Isaac 기본 바닥이 옅은 파랑(S 100~130)이라, 픽셀 수를 세면 바닥이 이김 | 파랑 S 하한을 160으로 올리고, 전체 픽셀 수 대신 가장 큰 덩어리 면적으로 판단 → 녹화본 18회 중 18회 정답 |
| 결과가 Isaac에 전달 안 됨 | 양쪽이 서로 상대 이름에 맞추다 엇갈림 (`/color_id` ↔ `/detected_color`) | `ros2 topic info -v`로 구독 노드를 확인하고 `/color_id`로 통일 |

연결 확인:

```bash
ros2 topic info /rgb -v | grep "Node name"              # Isaac 쪽 발행 노드가 보여야 함
ros2 topic info /color_id -v | grep "Node name"   # m0609_color_detector, pick_place_color
```

## Isaac 없이 혼자 테스트 (ros2 bag)

```bash
ros2 bag play ~/cobot3_ws/bags/color_test --loop        # 터미널 1 (bag은 git에 올리지 않음)
ros2 run m0609_color m0609_color_detector --ros-args -p show:=true   # 터미널 2
```
