# KIVY1 — Doosan M0609 모바일 조그 앱

안드로이드 폰 → Firebase → PC bridge → 두산 M0609 로봇.

## 빠른 실행 (개발 PC, 안드로이드 빌드 전)

```bash
pip install kivy
python3 main.py
```

PC 데스크톱에서 Kivy 창이 뜨고 동일한 인터페이스로 동작합니다.

## 안드로이드 APK 빌드

전제 조건 (Ubuntu 22.04):
```bash
sudo apt install -y python3-pip openjdk-17-jdk autoconf libtool pkg-config zlib1g-dev libncurses5-dev libncursesw5-dev libtinfo5 cmake libffi-dev libssl-dev
pip install --user buildozer cython
```

빌드:
```bash
cd ~/doobE/src/KIVY1
buildozer android debug
# → bin/m0609_jog-0.1.0-arm64-v8a-debug.apk 생성
```

처음 빌드는 Android SDK / NDK 자동 다운로드로 30분~1시간 소요. 이후엔 5분 이내.

## 폰에 설치

1. 폰에서 "출처를 알 수 없는 앱 설치 허용" 설정 활성
2. APK 파일을 폰으로 옮기기 (USB / 클라우드 / `adb install`):
   ```bash
   adb install bin/m0609_jog-0.1.0-arm64-v8a-debug.apk
   ```
3. 폰 홈 화면에 "M0609 Mobile Jog" 앱 아이콘 → 실행

자세한 단계는 `manage2/manage2/설명/Manage_jog_KIVY1.pptx` 참조.

## Firebase Realtime DB 보안 규칙 (개발용)

폰 앱은 Firebase **REST API** 로 직접 통신 (admin SDK 사용 안 함, 보안 키 폰에 안 둠).
다음 경로에 read/write 가 가능해야 함:

```json
{
  "rules": {
    "mobile_jog": { ".read": true, ".write": true },
    "robot_live_data": { ".read": true, ".write": true }
  }
}
```

⚠ 운영 환경에서는 Firebase Auth + 사용자 토큰으로 강화 필요.

## PC 측 bridge 실행

```bash
cd ~/doobE/src/manage2/manage2
python3 Manage_jog_KIVY.py
# 또는 Manage_view 의 '📱 모바일 조그' 탭
```

PC는 `~/cobot2_ws/install` 소싱되어 있어야 DSR_ROBOT2 사용 가능.
