# Doob-E Web + Robot Pick 실행 방법

## 0. 준비

이 브랜치를 사용한다.

```bash
cd ~/doobE/src
git fetch origin
git switch sh_integration_catch
빌드가 필요하면:

bash

cd ~/doobE
colcon build --symlink-install
1. 공통 환경 설정
새 터미널을 열 때마다 먼저 실행한다.

bash

source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
팀원마다 ROS_DOMAIN_ID가 다를 수 있으므로 본인 환경에 맞게 설정한다.

bash

export ROS_DOMAIN_ID=본인_DOMAIN_ID
예시:

bash

export ROS_DOMAIN_ID=74
2. 실행 순서
터미널 1: RealSense / YOLO 실행
팀에서 사용하는 RealSense와 YOLO 노드를 실행한다.

bash

# 예시
realsense
YOLO 결과는 /vision/detected_objects 토픽으로 publish되어야 한다.

터미널 2: 웹 서버 실행
bash

source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID

cd ~/doobE/src/robot_web
python3 server.py
브라우저에서 접속:

text


http://127.0.0.1:8000
터미널 3: 로봇 액션 노드 실행
처음에는 안전하게 좌표만 확인한다.

bash

source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID

cd ~/doobE/src/robot_web
python3 robot_action_node.py
이 모드는 기본적으로 DRY_RUN=True라서 로봇이 움직이지 않는다.

실제 로봇을 움직이려면:

bash

ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 python3 robot_action_node.py
3. 음성 명령 예시
웹 서버와 로봇 액션 노드가 켜진 상태에서 말한다.

text


빨간 볼트 잡아줘
노란 볼트 집어줘
빨강 볼트 잡아
명령이 들어오면 다음 흐름으로 동작한다.

text


음성 명령
→ YOLO 감지 결과에서 대상 선택
→ 카메라 좌표를 로봇 base 좌표로 변환
→ 로봇이 대상 위로 이동
→ pick 위치로 내려감
→ 그리퍼 닫음
→ 다시 위로 올라옴
현재는 “집기 후 들어 올리기”까지만 구현되어 있다.
박스에 놓는 동작은 아직 구현 전이다.

4. 자주 쓰는 실행 옵션
실제 pick 실행
bash

ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 python3 robot_action_node.py
천천히 pick 실행
bash

ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 ROBOT_PICK_VEL=5 ROBOT_PICK_ACC=5 python3 robot_action_node.py
pick 높이 보정
기본값은 -30mm이다.

bash

ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 ROBOT_PICK_Z_OFFSET_MM=-35 python3 robot_action_node.py
값이 더 작아질수록 더 아래로 내려간다.

예:

text


-20  → 덜 내려감
-30  → 기본값
-40  → 더 내려감
5. 주요 토픽
YOLO 감지 결과
text


/vision/detected_objects
웹 서버가 이 토픽을 받아 화면에 표시한다.

로봇 타겟 후보
text


/robot/target_candidate
웹 서버가 음성 명령과 YOLO 결과를 매칭한 뒤 로봇 액션 노드로 보내는 토픽이다.

로봇 상태
text


/robot/status
로봇 액션 노드가 현재 상태를 웹 화면으로 보내는 토픽이다.

6. 주의사항
.env 파일은 GitHub에 올리지 않는다.
OpenAI API Key는 브라우저 코드에 넣지 않는다.
처음 테스트할 때는 반드시 python3 robot_action_node.py로 DRY_RUN 상태를 먼저 확인한다.
실제 로봇을 움직일 때는 주변을 비우고 낮은 속도로 먼저 테스트한다.
ROS_DOMAIN_ID는 팀원마다 다를 수 있으므로 본인 환경값을 사용한다.
