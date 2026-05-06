#!/usr/bin/env bash
# build_apk.sh — buildozer 로 APK 빌드 후 doobe_jog.apk 로 깔끔하게 rename.
#
# 사용:
#   ./build_apk.sh           # debug 빌드
#   ./build_apk.sh release   # release 빌드 (서명 필요)
#
# 결과:
#   bin/doobe_jog.apk  ← 이 파일을 폰에 설치
set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

MODE="${1:-debug}"
echo "▶ buildozer android $MODE 빌드 시작..."
buildozer -v android "$MODE"

# buildozer 가 만든 원본 APK 찾기 (이름은 package.name + version + arch + mode)
ORIG=$(ls -t bin/doobe_jog-*.apk 2>/dev/null | head -1)
if [ -z "${ORIG:-}" ]; then
    echo "❌ bin/doobe_jog-*.apk 없음 — 빌드 실패?"
    exit 1
fi

OUT="bin/doobe_jog.apk"
cp -f "$ORIG" "$OUT"

echo ""
echo "✅ 완료"
echo "   원본: $ORIG"
echo "   복사: $OUT"
echo ""
echo "폰에 설치:"
echo "   adb install -r $OUT"
echo "   또는 파일을 폰으로 옮겨 직접 설치"
