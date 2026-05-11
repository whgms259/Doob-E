#!/usr/bin/env python3
"""기상청 단기예보 실황 API 동작 확인 스크립트.

사용:
    python3 test_kma_weather.py             # default 서울
    python3 test_kma_weather.py 부산
    python3 test_kma_weather.py "대전" "광주" "제주"

env: KMA_API_KEY 필요 (decoded key). ~/doobE/src/stt_node/stt_node/.env 자동 로드.
"""
from __future__ import annotations

import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

# stt_node/.env 자동 로드
try:
    from dotenv import load_dotenv
    _env_path = Path(__file__).parent.parent / "stt_node" / ".env"
    if _env_path.exists():
        load_dotenv(_env_path)
        print(f"[env] loaded {_env_path}")
except ImportError:
    print("[env] python-dotenv not installed — relying on shell env")

KMA_API_KEY = os.environ.get("KMA_API_KEY", "")
KMA_API_URL = "https://apis.data.go.kr/1360000/VilageFcstInfoService_2.0/getUltraSrtNcst"

CITY_GRID = {
    "서울": (60, 127), "seoul": (60, 127),
    "부산": (98, 76),  "busan": (98, 76),
    "대구": (89, 90),  "daegu": (89, 90),
    "인천": (55, 124), "incheon": (55, 124),
    "광주": (58, 74),  "gwangju": (58, 74),
    "대전": (67, 100), "daejeon": (67, 100),
    "울산": (102, 84), "ulsan": (102, 84),
    "세종": (66, 103), "sejong": (66, 103),
    "수원": (60, 121), "suwon": (60, 121),
    "제주": (52, 38),  "jeju": (52, 38),
    "춘천": (73, 134), "chuncheon": (73, 134),
    "강릉": (92, 131), "gangneung": (92, 131),
    "전주": (63, 89),  "jeonju": (63, 89),
    "포항": (102, 94), "pohang": (102, 94),
    "창원": (90, 77),  "changwon": (90, 77),
}

PTY_LABELS = {
    "0": "강수 없음", "1": "비", "2": "비/눈", "3": "눈",
    "4": "소나기", "5": "빗방울", "6": "빗방울/눈날림", "7": "눈날림",
}


def base_datetime():
    now = time.localtime()
    if now.tm_min < 45:
        prev = time.localtime(time.time() - 3600)
        return (
            f"{prev.tm_year}{prev.tm_mon:02d}{prev.tm_mday:02d}",
            f"{prev.tm_hour:02d}00",
        )
    return (
        f"{now.tm_year}{now.tm_mon:02d}{now.tm_mday:02d}",
        f"{now.tm_hour:02d}00",
    )


def fetch_weather(city: str):
    city_lower = city.lower().strip()
    if city_lower not in CITY_GRID:
        print(f"[skip] '{city}': 격자 좌표 없음 (지원: {', '.join(sorted(set(k for k in CITY_GRID if not k[0].isascii())))})")
        return
    nx, ny = CITY_GRID[city_lower]
    base_date, base_time = base_datetime()

    params = urllib.parse.urlencode({
        "serviceKey": KMA_API_KEY,
        "numOfRows": 10,
        "pageNo": 1,
        "dataType": "JSON",
        "base_date": base_date,
        "base_time": base_time,
        "nx": nx,
        "ny": ny,
    })
    url = f"{KMA_API_URL}?{params}"

    print(f"\n=== {city} (nx={nx}, ny={ny}) base={base_date} {base_time} ===")
    print(f"GET {url[:120]}...")

    try:
        with urllib.request.urlopen(url, timeout=8) as resp:
            raw = resp.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")[:500]
        print(f"[ERROR] HTTP {exc.code}\n  body: {body}")
        return
    except Exception as exc:
        print(f"[ERROR] HTTP failed: {exc}")
        return

    # JSON 또는 XML (에러 시 XML 반환되기도 함)
    if raw.lstrip().startswith("<"):
        print(f"[ERROR] non-JSON response (XML 가능성):")
        print(raw[:500])
        return

    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        print(f"[ERROR] JSON parse failed: {exc}")
        print(raw[:500])
        return

    header = data.get("response", {}).get("header", {})
    code = header.get("resultCode", "?")
    msg = header.get("resultMsg", "")
    print(f"resultCode={code} resultMsg={msg}")

    items = (
        data.get("response", {})
            .get("body", {})
            .get("items", {})
            .get("item", [])
    )
    if not items:
        print("[WARN] items 비어 있음")
        return

    values = {item["category"]: item["obsrValue"] for item in items}
    print(f"raw values: {values}")

    temp = values.get("T1H")
    humidity = values.get("REH")
    pty = values.get("PTY", "0")
    wind = values.get("WSD")
    rain = values.get("RN1")
    pty_label = PTY_LABELS.get(str(pty), "")

    parts = [f"지금 {city} 날씨는"]
    if pty_label and pty_label != "강수 없음":
        parts.append(f"{pty_label},")
    if temp is not None:
        parts.append(f"기온 {temp}도")
    if humidity is not None:
        parts.append(f", 습도 {humidity}퍼센트")
    if wind is not None and float(wind) >= 3.0:
        parts.append(f", 풍속 {wind}m/s")
    if rain is not None and float(rain) > 0:
        parts.append(f", 1시간 강수량 {rain}mm")
    if pty_label == "강수 없음":
        parts.append(", 강수 없음")
    msg = " ".join(parts).replace(" ,", ",") + "입니다."
    print(f"\n→ TTS output: {msg}")


def main(argv):
    if not KMA_API_KEY:
        print("[ERROR] KMA_API_KEY 환경변수 없음. .env에 등록했는지 확인.", file=sys.stderr)
        return 1

    key_preview = KMA_API_KEY[:8] + "..." + KMA_API_KEY[-4:]
    print(f"[env] KMA_API_KEY={key_preview} (len={len(KMA_API_KEY)})")

    cities = argv if argv else ["서울"]
    for city in cities:
        fetch_weather(city)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
