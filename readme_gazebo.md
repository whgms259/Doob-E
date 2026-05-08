# DooB-E Gazebo 시뮬레이션 셋업 가이드

`gazebo` / `server` 두 명령으로 시뮬레이션을 돌리기 위한 환경 구성 안내.
팀원이 내 `yun` 브랜치를 pull 받았을 때 추가로 해야 하는 작업을 정리한다.

---

## 1. 두 개의 워크스페이스가 필요하다

| 워크스페이스 | 저장소 / 브랜치 | 역할 |
|---|---|---|
| `~/doobE` | `Doob-E` (브랜치 `yun`) | 메인 코드 (`doobe_gazebo`, `robot_web`, `integration`, `stt` 등) |
| `~/cobot_ws` | `doosan-robot2` (브랜치 `gazebo`) | 두산 M0609 + Gazebo 모델/월드/launch |

`gazebo` alias가 호출하는 `ros2 launch doobe_gazebo doobe_gazebo.launch.py` 는
내부적으로 `dsr_gazebo2` 패키지의 launch를 include하므로 **두 워크스페이스 모두**
빌드되고 source되어 있어야 한다.

---

## 2. cobot_ws/doosan-robot2 동기화

팀원들은 이미 `~/cobot_ws/src/doosan-robot2`를 갖고 있으므로,
**내가 수정한 파일만 덮어쓰면 된다.** (또는 폴더를 통째로 지우고 내 브랜치를 pull)

### 방법 A — remote 추가 후 브랜치 체크아웃 (권장)

```bash
cd ~/cobot_ws/src/doosan-robot2
git remote add doobe git@github.com:yevettee/Doob-E.git   # 이미 있으면 스킵
git fetch doobe
git checkout -B gazebo doobe/gazebo
```

### 방법 B — 폴더 삭제 후 다시 clone

```bash
cd ~/cobot_ws/src
rm -rf doosan-robot2
git clone -b gazebo git@github.com:yevettee/Doob-E.git doosan-robot2
```

### 수정된 파일 목록 (참고)

원본 doosan-robot2 대비 변경/추가된 파일들:

```
dsr_description2/xacro/d435i.xacro
dsr_gazebo2/launch/dsr_gazebo.launch.py
dsr_gazebo2/launch/spawn_objects.launch.py
dsr_gazebo2/worlds/doobe.sdf
dsr_gazebo2/worlds/doobe_gui.config
dsr_gazebo2/model/messy_place/model.sdf
dsr_gazebo2/model/{hammer,knife,pliers,screwdriver,wrench}/model.{sdf,config}
```

---

## 3. doobE 워크스페이스 pull

```bash
cd ~/doobE/src
git fetch origin
git checkout yun
git pull
```

---

## 4. 빌드

두 워크스페이스 각각 빌드한다.

```bash
# doosan-robot2
cd ~/cobot_ws
colcon build --symlink-install
source install/setup.bash

# doobE
cd ~/doobE
colcon build --symlink-install
source install/setup.bash
```

`build` alias가 설정되어 있으면 그대로 사용해도 된다.

---

## 5. bashrc alias 확인

`gazebo`, `server` alias가 두 overlay를 모두 source하도록 설정되어 있어야 한다.
아래와 같은 형태인지 `~/.bashrc`에서 확인:

```bash
alias gazebo='source ~/cobot_ws/install/setup.bash && \
              source ~/doobE/install/setup.bash && \
              ros2 launch doobe_gazebo doobe_gazebo.launch.py'

alias server='source ~/doobE/install/setup.bash && \
              python3 ~/doobE/src/robot_web/server.py'
```

(실제 alias는 각자 환경에 맞게)

---

## 6. 실행

```bash
# 터미널 1
gazebo

# 터미널 2
server
# → http://localhost:8000 접속
```

---

## 7. 자주 보는 에러

| 에러 | 원인 | 해결 |
|---|---|---|
| `Package 'dsr_gazebo2' not found` | `cobot_ws` overlay 미source | `source ~/cobot_ws/install/setup.bash` |
| `Package 'doobe_gazebo' not found` | `doobE` overlay 미source 또는 미빌드 | `cd ~/doobE && colcon build` 후 source |
| Gazebo가 빈 월드로 뜸 / 로봇 없음 | `doosan-robot2` 가 `gazebo` 브랜치가 아님 | 위 2번 단계 다시 수행 |
| 볼트/너트가 안 뜸 | `spawn_objects.launch.py` 누락 (구버전) | `dsr_gazebo2/launch/spawn_objects.launch.py` 갱신 |
| 카메라 이미지 없음 | `d435i.xacro` 의 depth 플러그인 미반영 | `dsr_description2/xacro/d435i.xacro` 갱신 |
| `best.pt` 없음 | YOLO 모델은 git에서 제외됨 | `~/doobE/src/robot_web/best.pt` 직접 배치 |
| `OPENAI_API_KEY` 없음 | `.env` 미생성 | `~/doobE/src/stt/stt/.env` 에 키 작성 |

---

## 8. 체크리스트

- [ ] `~/cobot_ws/src/doosan-robot2` 가 `gazebo` 브랜치 (또는 수정 파일 덮어쓰기 완료)
- [ ] `~/doobE/src` 가 `yun` 브랜치 최신
- [ ] `cobot_ws`, `doobE` 둘 다 `colcon build` 성공
- [ ] `robot_web/best.pt` 배치
- [ ] `stt/stt/.env` 에 `OPENAI_API_KEY` 설정
- [ ] `gazebo` 실행 시 Gazebo에 M0609 + 책상 + 너트가 보임
- [ ] `server` 실행 시 `http://localhost:8000` 에서 카메라 영상 확인
