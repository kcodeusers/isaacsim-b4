# isaacsim-b4 (협동3 10기 Isaac Sim)

## 환경
| 항목 | 버전 |
|---|---|
| Ubuntu | 24.04 |
| NVIDIA 드라이버 | 580.196.07 (고정) |
| Isaac Sim | 5.1.0 (`~/isaacsim`) |
| ROS 2 | Jazzy |
| Python | ROS 3.12 / Isaac 내장 3.11 |
| ROS_DOMAIN_ID | 150 |
| RMW | rmw_fastrtps_cpp |

## 폴더 구조
```
cobot3_ws/          ← 저장소 루트
├── src/            ROS2 패키지 (colcon build, ros2 run)
│   └── m0609/<이름>/
├── isaacpjt/       Isaac Sim 스크립트 (빌드 안 함, isaac_python)
│   └── basic/<이름>/
├── docs/           팀 규칙 문서
└── build/ install/ log/   (.gitignore 로 제외)
```

## 터미널 사용 규칙
- ROS 터미널: `ros_set` → `ros2 run ...`
- Isaac 터미널: `isaac_ros` → `isaac` 또는 `isaac_python 파일.py`
- 한 터미널에 ROS와 Isaac을 같이 쓰지 않는다 (Python 3.12 / 3.11 충돌).

## 작업 흐름
```bash
cd ~/cobot3_ws
git pull origin main --rebase
# 내 이름 폴더에서 작업
git add <경로>
git commit -m "<타입>: <내용>"
git pull origin main --rebase
git push
```
- 다른 사람 폴더는 건드리지 않는다.
- 자세한 규칙: [docs/git-규칙.md](docs/git-규칙.md), [docs/한글_깃허브_규칙.md](docs/한글_깃허브_규칙.md)
- 기록 규칙: [docs/포트폴리오_규칙.md](docs/포트폴리오_규칙.md)
