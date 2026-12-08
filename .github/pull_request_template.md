## 작업 내용
<!-- 무엇을 왜 했는지 한두 줄로 -->


## 작업 분류
- [ ] feat: 기능 추가
- [ ] fix: 버그 수정
- [ ] docs: 문서
- [ ] chore: 설정·기타

## 변경 사항
<!-- 바뀐 파일·폴더와 핵심 변경을 적는다 -->
-

## 실행·테스트 방법
<!-- 리뷰어가 그대로 따라 할 수 있게 명령어로 적는다 -->
```bash
# ROS 패키지 (ROS 터미널)
cd ~/cobot3_ws && colcon build --packages-select <패키지>
source install/setup.bash
ros2 run <패키지> <노드>

# Isaac Sim 스크립트 (Isaac 터미널)
isaac_ros
isaac_python isaacpjt/<경로>/<파일>.py
```

## 결과 (스크린샷 / 영상 / gif)
<!-- 동작하는 모습을 꼭 첨부한다. 화면 캡처: Flameshot, 화면 녹화·gif: Peek -->


## 트러블슈팅 (있으면)
<!-- 포트폴리오 재료: 문제 인식 → 접근 방식 → 해결 → 기반 기술 -->
- **문제 인식**:
- **접근 방식**:
- **해결**:
- **기반 기술**:

## 체크리스트
- [ ] 내 폴더(또는 맡은 역할 폴더)만 수정했다
- [ ] `build/`, `install/`, `log/`, `__pycache__/` 가 포함되지 않았다
- [ ] 커밋 메시지가 `<타입>: <내용>` 형식이다
- [ ] `git pull origin main --rebase` 로 최신 main 위에 올렸다
- [ ] 실행해서 동작을 확인했다 (`colcon build` / `isaac_python`)
- [ ] 결과 스크린샷·영상을 첨부했다

## 리뷰어에게
<!-- 특히 봐 줬으면 하는 부분, 고민한 부분 -->

