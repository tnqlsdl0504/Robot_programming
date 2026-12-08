# v11: 수신 후 ROS 발행 대기시간 개선 (실험용 별도 시리얼 실행)

## 변경 범위
- 실측 v10 기록 `v10_diagnostics_20261208_140639.zip`의 설치 시리얼 소스를 기준으로 `serial_feedback_v11.py` 추가. 설치된 파일은 변경하지 않는다.
- 유효한 R 응답을 수신하면 GuardCondition으로 ROS 실행기를 깨워 새 관절 상태를 발행한다. RX 스레드에서 직접 publish하지 않는다. 기존 100ms 타이머 발행 경로는 fallback으로 유지한다. 두 경로에서 패킷 번호로 중복을 방지한다. 새 패킷이 여러 개 쌓이면 v10처럼 최신 상태를 사용한다.
- 2초마다 RX 해석 완료 → ROS publish 호출 시작 시간의 평균/최대 및 표본 수를 기존 진단 로그에 추가한다. 펌웨어/USB 왕복 지연이나 구독자 수신 시간은 포함하지 않는다.
- 100ms TX 타이머, 9600 기본 baudrate, 명령/응답 포맷, 500ms 재시도, 2초 보드 진단, 기존 오류 검사 모두 유지. 통신 주기 자체는 높이지 않았다. 기존 헤더/CRC 부재, 응답 지연, 마커 유실 후 기존 목표각 유지 한계는 남는다.
- `twolink_vs/` 전체와 Gazebo 파일, `angle_report.py`는 v10과 동일. 기존 FK/IK, EMA 0.6, Kp 0.65, 선행 0.18~0.30rad, 증분 0.07rad, 관절 한계와 재검출 램프 유지. 펌웨어나 PID 변경 없음. 연속 회전 기본 비활성 상태 유지.
- `check_serial_source.py`는 설치 시리얼 모듈의 SHA256만 비교. 일치해도 실제 펌웨어 호환/실물 안전을 보증하지 않는다. 불일치하면 실험 실행을 중단하고 원래 `serial` 모드 사용.
- `record_v11.py`는 원본 설치 시리얼과 실험용 시리얼 사본을 저장하고 기존 진단 토픽을 기록한다. `/serial_interface` 파라미터 덤프에 `v11_feedback_on_receive: true`가 있으면 실험 모드의 근거가 된다. 기록 시 실행 파라미터 확인을 위해 노드를 모두 시작한 후 기록한다.

## 실행
기존 노드 종료 및 실제 비상정지 수단 확보, 안전한 작업 범위와 정상 보드 초기화 확인. 원래 시리얼과 실험용 시리얼은 절대 동시에 실행하지 않는다. 각 명령은 별도 터미널.
```
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST bash ~/twolink_vision_final_v11/run.sh camera
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST bash ~/twolink_vision_final_v11/run.sh aruco
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST bash ~/twolink_vision_final_v11/run.sh serial-fast
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST bash ~/twolink_vision_final_v11/run.sh view
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST bash ~/twolink_vision_final_v11/run.sh controller
```
실험용 serial-fast는 `SERIAL` 확인 입력 필요. controller는 기존 `START` 확인 입력 필요. `/vs/debug_image` 선택. 먼저 정상 거리의 정지 마커로 확인하고 느린 이동으로 시험. 비정상 동작 즉시 물리적 정지. 실물 검증 전 속도 개선 보장 없음. 기존 `serial` 모드로 돌아가려면 물리적으로 정지, controller와 serial-fast 종료 후 원래 serial 및 controller를 다시 실행.
```
source /opt/ros/lyrical/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=56
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 ~/twolink_vision_final_v11/record_v11.py
```
Ctrl+C로 기록 종료 후 ~/v11_diagnostics_*.zip 업로드. 기록 종료는 로봇 정지가 아니다. CPU 부하 줄이려면 `--no-images` 선택 (시야 분석 불가). `V11 RX-to-ROS publish start` 로그로 실제 대기시간 확인. v10의 동일 지연은 직접 계측되지 않았으므로 정량 개선율 산출 불가. 동일한 마커 이동 시험으로 속도, 정착시간, 관절 선행, 유실률을 비교한다.

## 검증
`python3 validation/test_serial_feedback.py`는 ROS 없는 모의 테스트. 기존 controller/adaptive lead/periodic IK/vision 테스트도 통과. 실제 ROS 실행기 스케줄링, USB 연결 및 실제 모터 동작은 미검증.
