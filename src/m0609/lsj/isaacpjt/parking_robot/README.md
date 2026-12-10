# Isaac Sim 타이어 클램핑 운송 로봇

Isaac Sim 5.1에서 `parking_robot_demo.usda`를 열고 **Play**를 누르면 앞·뒤 로봇이 테스트 차량의 타이어를 양쪽에서 조여 들어 올립니다. 데모는 두 로봇을 차량의 각 차축 아래에 배치한 상태에서 시작합니다. 두 USD 파일은 같은 폴더에 둡니다.

| 파일 | 용도 |
| --- | --- |
| `parking_robot.usda` | 다른 스테이지에 Reference로 추가할 수 있는 단일 로봇. 초기 암 위치는 열림입니다. |
| `parking_robot_demo.usda` | 2.72 m 휠베이스의 1,100 kg 테스트 차량, 앞·뒤 로봇, 바닥 및 CPU PhysX 씬. |
| `generate.py` | 두 USD를 생성하는 OpenUSD Python 소스. `pxr`를 불러올 수 있는 Python 환경에서 실행합니다. |

## 조인트 구동

- `Joints/clamp_FL`, `clamp_FR`, `clamp_RL`, `clamp_RR`의 **Linear Drive → Target Position**을 `0.14` m로 설정하면 암이 닫힙니다. `0` m로 되돌리면 열립니다. 데모는 닫힘 목표가 설정되어 있습니다.
- 들어 올린 뒤 `robot_front`와 `robot_rear` 각각의 `Joints/drive_L`, `drive_R`에서 **Angular Drive → Target Velocity**를 모두 `180` °/s로 설정하면 +X 방향으로 함께 이동합니다. 정지할 때는 네 값을 모두 `0`으로 되돌립니다.
- 차체의 앞·뒤 `Lidar_Front`, `Lidar_Rear`는 지면 기준 68 mm 높이의 PhysX 라이다입니다. 센서를 사용하려면 Isaac Sim의 `isaacsim.sensors.physx` 확장을 활성화합니다.

차체 높이는 약 100 mm입니다. 로봇 한 대에는 차동 구동 바퀴 2개, 직선 클램핑 암 4개, 자유 회전 롤러 4개가 있습니다. 로봇 내부 자체 충돌은 꺼져 있고 타이어·롤러·지면 사이의 접촉은 활성화되어 있습니다.

## 검증 범위

Isaac Sim 5.1의 CPU PhysX에서 테스트 차량이 약 56 mm 상승했습니다. 들어 올린 상태에서 네 구동 바퀴를 180 °/s로 설정한 뒤 약 4초 동안 차량이 +X 방향으로 약 0.48 m 이동했습니다. 테스트 차량은 타이어가 고정된 단순 강체입니다. GUI 렌더링과 라이다 출력은 확인하지 못했습니다.
