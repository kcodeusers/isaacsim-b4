# 수납형 단일 차량 운송 로봇

Isaac Sim에서 **`parking_sequence.usd`를 열고 타임라인의 Play 버튼**을 누릅니다. 차량, 바닥, 로봇이 포함된 약 14초짜리 재생 씬입니다. 기본 시점에서 차량 하부가 잘 보이지 않으면 Viewport의 카메라를 `/World/TireContact`로 바꿉니다. `/World/Approach`는 로봇의 진입을 보는 사선 시점입니다.

| 재생 시간 | 보이는 동작 |
| --- | --- |
| 0–9초 | 길이 약 1.8 m로 수납된 로봇이 차량 뒤에서 하부로 진입합니다. |
| 약 9초 | 전후 스캐너가 네 타이어 안쪽 면을 찾습니다. 녹색 선은 PhysX에서 검출한 레이 히트의 일부입니다. |
| 9–12초 | 앞뒤 차축 모듈과 좌우 캐리지가 순서대로 감지 위치에 맞춰 전개됩니다. |
| 12–14초 | 여덟 롤러가 타이어의 앞뒤를 조여 네 바퀴를 들어 올립니다. |

재생 씬은 CPU PhysX에서 기록한 링크의 움직임을 타임라인으로 재생합니다. 다른 차량으로 센싱과 접촉을 다시 계산하려면 `build_parking_sequence.py`의 시험 차량 및 접근 조건을 바꾸고 다시 실행합니다. 이번 시험은 직선 진입 경로와 테스트 차량의 타이어 폭을 사용했고, 감지한 타이어 위치로 전개량을 계산했습니다. 테스트 차량은 기준 휠베이스 2.72 m, 좌우 타이어 중심 간 거리 1.56 m, 질량 1,100 kg의 단순 강체입니다. 차체가 약 57 mm 상승했습니다.

## URDF와 구동

`four_tire_parking_carrier.urdf`를 Isaac Sim 5.1 URDF Importer로 가져올 때 **Fix Base**와 **Self Collision**은 끄고 **Import Inertia Tensor**를 켭니다. 좌표는 +X 전방, +Y 좌측, +Z 위쪽이고 차체 높이는 약 99 mm입니다. `scanner_front`와 `scanner_rear`는 장착 기준 프레임입니다. 실제 레이 측정과 제어는 Python에서 실행됩니다.

| 조인트 | 수량 | 제어 |
| --- | ---: | --- |
| `extend_*` | 2 | 감지한 차축 위치에 맞춰 전후 모듈을 독립적으로 0–1.0 m 전개합니다. |
| `deploy_*` | 4 | 감지한 타이어 위치에 맞춰 좌우 캐리지를 0–0.46 m 전개합니다. |
| `clamp_*` | 8 | 전개가 끝난 뒤 0–0.19 m로 닫습니다. |
| `drive_*` | 4 | 접근·정지에 쓰는 바퀴 속도 제어입니다. |
| `spin_*` | 8 | 타이어 접촉 롤러가 자유 회전하도록 Drive를 제거합니다. |

### CPU PhysX 재계산

워크스페이스 루트에서 실행합니다. 스크립트는 같은 워크스페이스의 `isaacpjt/parking_robot/parking_robot_demo.usda`에서 테스트 차량과 바닥을 가져오고, 최신 URDF를 임시 위치에 가져와 계산합니다. 완료하면 `parking_sequence.usd`를 갱신합니다.

```bash
isaac_dir=/home/rokey/isaacsim
"$isaac_dir/kit/kit" "$isaac_dir/kit/apps/omni.app.empty.kit" \
  --enable isaacsim.asset.importer.urdf \
  --ext-folder "$isaac_dir/extscache" --ext-folder "$isaac_dir/exts" \
  --no-window --/app/renderer/enabled=false \
  --exec "$PWD/isaacpjt/single_parking_robot/build_parking_sequence.py"
```
