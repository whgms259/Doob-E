#!/usr/bin/env python3
"""기상청 단기예보(getVilageFcst) API 동작 확인 스크립트.

사용:
    python3 test_kma_weather.py             # default 서울
    python3 test_kma_weather.py 부산
    python3 test_kma_weather.py "대전" "광주" "제주"

env: KMA_API_KEY 필요 (data.go.kr decoded key). ~/doobE/src/stt_node/stt_node/.env 자동 로드.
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

try:
    from dotenv import load_dotenv
    _env_path = Path(__file__).parent.parent / "stt_node" / ".env"
    if _env_path.exists():
        load_dotenv(_env_path)
        print(f"[env] loaded {_env_path}")
except ImportError:
    print("[env] python-dotenv not installed — relying on shell env")

KMA_API_KEY = os.environ.get("KMA_API_KEY", "")
KMA_API_URL = "https://apis.data.go.kr/1360000/VilageFcstInfoService_2.0/getVilageFcst"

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
SKY_LABELS = {"1": "맑음", "3": "구름많음", "4": "흐림"}
BASE_HOURS = [2, 5, 8, 11, 14, 17, 20, 23]


def base_datetime():
    now_epoch = time.time() - 15 * 60
    now = time.localtime(now_epoch)
    hour = now.tm_hour
    base_hour = None
    for bh in reversed(BASE_HOURS):
        if bh <= hour:
            base_hour = bh
            break
    if base_hour is None:
        y = time.localtime(now_epoch - 86400)
        return f"{y.tm_year}{y.tm_mon:02d}{y.tm_mday:02d}", "2300"
    return (
        f"{now.tm_year}{now.tm_mon:02d}{now.tm_mday:02d}",
        f"{base_hour:02d}00",
    )


def fetch_weather(city: str):
    key = city.lower().strip()
    if key not in CITY_GRID:
        print(f"[skip] '{city}': 격자 좌표 없음")
        return
    nx, ny = CITY_GRID[key]
    base_date, base_time = base_datetime()

    params = urllib.parse.urlencode({
        "serviceKey": KMA_API_KEY,
        "numOfRows": 1000,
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
        with urllib.request.urlopen(url, timeout=10) as resp:
            raw = resp.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")[:500]
        print(f"[ERROR] HTTP {exc.code}\n  body: {body}")
        return
    except Exception as exc:
        print(f"[ERROR] HTTP failed: {exc}")
        return

    if raw.lstrip().startswith("<"):
        print(f"[ERROR] non-JSON response (XML):\n{raw[:500]}")
        return

    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        print(f"[ERROR] JSON parse failed: {exc}\n{raw[:500]}")
        return

    header = data.get("response", {}).get("header", {})
    print(f"resultCode={header.get('resultCode')} msg={header.get('resultMsg')}")

    items = data.get("response", {}).get("body", {}).get("items", {}).get("item", [])
    print(f"total items: {len(items)}")
    if not items:
        return

    # 현재시각 이상 가장 가까운 fcstDate+fcstTime
    now = time.localtime()
    today_str = f"{now.tm_year}{now.tm_mon:02d}{now.tm_mday:02d}"
    target_hour = now.tm_hour
    slot_candidates = sorted({
        (it["fcstDate"], it["fcstTime"])
        for it in items if it.get("fcstDate") and it.get("fcstTime")
    })
    target_slot = None
    for d, t in slot_candidates:
        if d > today_str or (d == today_str and int(t[:2]) >= target_hour):
            target_slot = (d, t)
            break
    if target_slot is None:
        target_slot = slot_candidates[-1]

    fdate, ftime = target_slot
    slot_values = {
        it["category"]: it["fcstValue"]
        for it in items if it.get("fcstDate") == fdate and it.get("fcstTime") == ftime
    }
    print(f"target slot: {fdate} {ftime} → {slot_values}")

    temp = slot_values.get("TMP")
    sky = slot_values.get("SKY")
    pty = slot_values.get("PTY", "0")
    humidity = slot_values.get("REH")
    wind = slot_values.get("WSD")
    pop = slot_values.get("POP")

    sky_label = SKY_LABELS.get(str(sky), "")
    pty_label = PTY_LABELS.get(str(pty), "")

    hour_label = f"{int(ftime[:2])}시"
    date_label = "오늘" if fdate == today_str else fdate
    parts = [f"{date_label} {hour_label} 기준 {city} 날씨는"]
    if pty_label and pty_label != "강수 없음":
        parts.append(f"{pty_label},")
    elif sky_label:
        parts.append(f"{sky_label},")
    if temp is not None:
        parts.append(f"기온 {temp}도")
    if humidity is not None:
        parts.append(f", 습도 {humidity}퍼센트")
    if pop is not None and int(float(pop)) > 0:
        parts.append(f", 강수확률 {pop}퍼센트")
    if wind is not None and float(wind) >= 3.0:
        parts.append(f", 풍속 {wind}m/s")
    msg = " ".join(parts).replace(" ,", ",") + "입니다."
    print(f"\n→ TTS output: {msg}")


def main(argv):
    if not KMA_API_KEY:
        print("[ERROR] KMA_API_KEY 환경변수 없음", file=sys.stderr)
        return 1
    print(f"[env] KMA_API_KEY={KMA_API_KEY[:8]}...{KMA_API_KEY[-4:]} (len={len(KMA_API_KEY)})")
    for city in (argv if argv else ["서울"]):
        fetch_weather(city)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
