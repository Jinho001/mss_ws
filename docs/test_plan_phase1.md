# MSS 1차 실물 연동 및 자율주행 테스트 계획서 (Phase 1)
> **작성일**: 2026-04-20
> **테스트 목적**: SShopy(물류 셔틀)의 자율주행과 FrontJet/WareJet(암 로봇) 간의 상태(상호작용) 동기화가 설계된 UML 상태 머신 흐름대로 진행되는지 실물 기기에서 검증합니다.

---

## 📌 0. 사전 준비 (Prerequisites)
1. **네트워크**: 모든 PC 및 라즈베리파이가 **동일한 Wi-Fi** 망에 연결되어 있는지 확인.
2. **도메인 ID 설정**: 모든 기기의 터미널에 `export ROS_DOMAIN_ID=101`이 설정되어야 합니다. (`~/.bashrc`에 추가 권장)
3. **소스코드 최신화**:
   - 각 로봇 기기에서 `cd ~/mss_ws/src && git pull` 실행
   - `cd ~/mss_ws && colcon build --symlink-install` 수행 후 `source install/setup.bash`
4. **맵(Map) 파일 준비**: SShopy(Pinky) 라즈베리파이에 저장된 `map.yaml` 파일의 **절대 경로**를 미리 파악해 둡니다.

---

## 🚀 1. 기기별 구동 순서 (Launch Sequence)

### [기기 1] FrontJet (입고/회수 암 로봇 PC)
```bash
ros2 launch moosinsa_bringup frontjet_pc.launch.py
```
> **정상 동작**: 로봇 팔이 초기화되고 IDLE(Home) 포즈로 이동하며 대기 모드 진입.

### [기기 2] WareJet (창고 암 로봇 PC)
```bash
ros2 launch moosinsa_bringup warejet_pc.launch.py
```
> **정상 동작**: 로봇 팔이 초기화되고 IDLE(Home) 포즈로 이동하며 대기 모드 진입.

### [기기 3] SShopy (Pinky 1번 라즈베리파이)
```bash
# map 경로는 실제 라즈베리파이에 위치한 경로로 변경해주세요.
ros2 launch sshopy_controller sshopy_bringup.launch.py namespace:=sshopy1 map:=/home/pinky/mss_ws/src/devices/sshopy/vendor/pinky_pro/pinky_navigation/map/my_map.yaml
```
> **정상 동작**: 라이다, 모터 드라이버, Nav2가 켜지고 `sshopy_node`가 실행됨. 에러 없이 `SShopy 노드 시작! Namespace: /sshopy1` 로그가 출력되어야 함.

### [기기 4] Main PC (관제용 모니터링 PC)
```bash
ros2 launch moosinsa_bringup main_pc.launch.py
```
> **정상 동작**: RViz가 열리며 맵 위에 SShopy의 위치가 표시됨. 초기 위치(Initial Pose)가 안 맞다면 RViz의 `2D Pose Estimate` 버튼으로 SShopy의 현재 위치를 찍어줍니다.

---

## 🎬 2. 테스트 진행 (Action Trigger)

Main PC에서 새 터미널을 열고, SShopy에게 **입고 시나리오 시작 명령**을 내립니다.
```bash
ros2 action send_goal /sshopy1/move nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}}}"
```

---

## 👀 3. 관전 포인트 (Expected Behaviors)

이 흐름이 중간에 멈춤 없이 끝까지 이어지는지가 1차 테스트의 핵심입니다.

| 순서 | 주체 | 예상 동작 및 확인 사항 | 체크리스트 |
|:---:|:---|:---|:---|
| 1 | **SShopy** | Nav2를 이용해 **FrontJet을 향해 자율주행** 시작. (현재 하드코딩된 frontjet 좌표로 이동) | [ ] 주행 성공 여부 |
| 2 | **SShopy** | 목적지에 도착 후, `/sshopy1/arrived` (True) 토픽 퍼블리시. | [ ] 토픽 전송 여부 |
| 3 | **FrontJet**| `arrived` 신호를 수신하고 **허공에서 Pick & Place 모션** 수행. | [ ] 팔이 움직이는가? |
| 4 | **FrontJet**| 모션이 끝나면 `/sshopy1/load_complete` (True) 토픽 퍼블리시. | [ ] 토픽 전송 여부 |
| 5 | **SShopy** | `load_complete` 신호 수신 즉시, **WareJet을 향해 자율주행** 시작. | [ ] 지연 없는 출발 |
| 6 | **SShopy** | 목적지에 도착 후, `/sshopy1/warejet_arrived` (True) 토픽 퍼블리시. | [ ] 토픽 전송 여부 |
| 7 | **WareJet** | 신호를 수신하고 **허공에서 Pick & Place 모션** 수행. | [ ] 팔이 움직이는가? |
| 8 | **WareJet** | 모션 종료 후 하역 완료 신호 퍼블리시 및 1차 사이클 종료. | [ ] 전체 시나리오 완주 |

---

## 🛠 4. 트러블슈팅 (문제가 발생할 경우)

- **SShopy가 처음부터 출발을 안 할 경우**: RViz에서 로봇의 초기 위치가 잘못 지정되었거나 장애물에 가로막혀 경로 생성을 실패했을 가능성이 큽니다.
- **도착은 했는데 로봇 팔이 안 움직일 경우**: 네트워크 문제일 수 있습니다. Main PC에서 `ros2 topic echo /sshopy1/arrived`를 쳐서 SShopy가 신호를 제대로 쏘는지 확인하세요.
- **로봇 팔이 이상한 각도로 꺾일 경우**: 아직 웨이포인트 정밀 티칭 전이므로 발생하는 IK 문제입니다. 이 부분은 2차 테스트(정밀 좌표 파라미터화)에서 해결할 예정이므로 동작이 넘어가는지만 보면 됩니다.
