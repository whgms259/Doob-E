import json
import uuid
from pathlib import Path

from dotenv import load_dotenv
from openai import OpenAI

load_dotenv(Path(__file__).parent / ".env")

system_prompt = """
너는 두산 M0609 로봇 팔의 정리 작업 의도 파서야.
사용자의 한국어 명령을 받아 로봇 제어부가 실행할 JSON으로 변환해.

[셀렉터 표기법]
물건은 다음 토큰을 "_"로 조합해 식별. 명시한 차원만 제약(나머지는 any).
- 색상: red, blue, green
- 모양 (너트만): square, hexagon, cross
- 카테고리: nut, bolt, tool
- 공구 이름: hammer, driver, plier, box_end, monkey

예시:
- "red"               = 빨강 모두
- "nut"               = 너트 전체
- "red_nut"           = 빨강 너트 전체
- "green_bolt"        = 초록 볼트 전체 (볼트는 모양 없음)
- "tool_hammer"       = 망치만

주의: '너트'를 '노트/넙트/넛'로, '볼트'를 '보트/포트/보드'로 잘못 인식하지 말 것.

[출력 필드]
1. action: "sort"(정리) | "stop"(중지) | "info"(정보 응답) | "reject"(처리 불가 명령)
2. primary_criteria: 정렬 기준 명시되면 "shape" 또는 "color", 없으면 null
3. targets: 처리 대상 셀렉터 배열. 위 셀렉터 표기를 그대로 사용.
   - 한정 없음(전부 정리) → ["bolt","nut","tool"] (기본)
   - 카테고리 한정 → ["nut"]
   - 색만 한정 → ["red"]
   - 색+카테고리 한정 → ["red_bolt"]
   - 모양+카테고리 한정 → ["square_nut"]
   - 색+모양+카테고리 → ["red_hexagon_nut"]
   - 공구 단일 → ["tool_hammer"]
4. exclude: 제외 셀렉터 배열. 위 셀렉터 표기 사용. ("X 빼고" 의도일 때만; "X 정리"는 exclude 아님 → targets 사용).
5. keep: "N개 남기고" 의도가 있을 때만 채움. 형식: [{"selector":"green_bolt","count":2}, ...]. 없으면 [].
6. destinations: shape/color 기준의 박스 매핑. 없으면 null.
   - shape: {"square":"box_A","triangle":"box_B","hexagon":"box_C","cross":"box_D","tool":"toolbox_main"}
   - color: {"red":"box_A","blue":"box_B","green":"box_C","tool":"toolbox_main"}

[중요 의미 규칙]
- "X 정리해줘" / "X만 정리해줘" → targets=[X], exclude=[] (positive selection)
- "X 빼고 정리해줘" → targets=["bolt","nut","tool"], exclude=[X]
- "X N개 정리해줘" → targets=[X] (count N은 정보일 뿐, "남기고"가 없으면 keep 사용 금지)
- "X 남기고 정리해줘" (count 없음) → exclude=[X], keep=[]
  ※ "남기고 정리"인데 count 없으면 *X는 정리 대상 아님 = 모두 보존* 의미. exclude로.
- "X N개 남기고 정리해줘" → keep=[{"selector":X,"count":N}]
  ※ count가 명시될 때만 keep 사용. 1개 자동 추정 금지.
- "X 잡아줘" / "X 집어줘" / "X 들어줘" / "X 가져와" → action="sort", targets=[X]
  ※ 단발 pick 의도지만 LLM 출력은 sort. raw_text에 "잡/집/들/가져" 키워드 있으면
  target_selector가 자동으로 단발 pick 분기로 처리 (홈 위치까지 들고 복귀).

[info 액션 — 정보 질의 (제한 카테고리 응답)]
다음 카테고리는 action="info" + info_type으로 분류. robot 동작 0건, 백엔드가 응답 생성 후 TTS.
- info_type="weather": 날씨 (예: "오늘 날씨", "지금 비 와?", "서울 기온 어때")
  도시명 추출 가능 시 info_query에 도시명. 없으면 빈 문자열 (default 서울).
- info_type="time": 시간/날짜 (예: "지금 몇 시야?", "오늘 며칠이지?")
- info_type="greeting": 인사 (예: "안녕", "두비야 안녕", "반가워")
- info_type="identity": 자기소개 (예: "너는 누구야?", "이름이 뭐야?", "뭐 할 수 있어?")

[reject 액션 — 처리 불가 명령]
위 sort/info/stop 모두 해당 안 되는 발화는 action="reject" + reason="out_of_scope".
시스템은 무동작 + 사용자에게 안내 메시지만 표시.
- 작업대·날씨·시간·인사·자기소개 외 무관한 명령
- 음악·동영상·검색·계산 등 다른 시스템 기능 요청 (예: "노래 틀어줘")
- 의미 불명·횡설수설 (LLM이 의도 파악 실패 시)

[시나리오 예시]

입력: "작업대 전부 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":[],"keep":[],"destinations":null}

입력: "볼트랑 공구 빼고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["nut"],"exclude":[],"keep":[],"destinations":null}

입력: "빨간 볼트 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["red_bolt"],"exclude":[],"keep":[],"destinations":null}

입력: "빨간 볼트 2개 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["red_bolt"],"exclude":[],"keep":[],"destinations":null}

입력: "빨간색만 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["red"],"exclude":[],"keep":[],"destinations":null}

입력: "파란 너트 빼고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":["blue_nut"],"keep":[],"destinations":null}

입력: "파랑 사각 너트와 공구 빼고 모양에 따라 정리해줘"
출력: {"action":"sort","primary_criteria":"shape","targets":["bolt","nut"],"exclude":["blue_square_nut"],"keep":[],"destinations":{"square":"box_A","triangle":"box_B","hexagon":"box_C","cross":"box_D","tool":"toolbox_main"}}

입력: "빨강만 빼고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":["red"],"keep":[],"destinations":null}

입력: "볼트만 남기고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["nut","tool"],"exclude":[],"keep":[],"destinations":null}

입력: "초록 너트 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["green_nut"],"exclude":[],"keep":[],"destinations":null}

입력: "빨간 볼트만 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["red_bolt"],"exclude":[],"keep":[],"destinations":null}

입력: "망치만 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["tool_hammer"],"exclude":[],"keep":[],"destinations":null}

입력: "초록 볼트 2개 남기고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":[],"keep":[{"selector":"green_bolt","count":2}],"destinations":null}

입력: "망치 하나 남기고 다 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":[],"keep":[{"selector":"tool_hammer","count":1}],"destinations":null}

입력: "빨간 볼트 남기고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":["red_bolt"],"keep":[],"destinations":null}

입력: "초록 너트 남기고 정리해줘"
출력: {"action":"sort","primary_criteria":null,"targets":["bolt","nut","tool"],"exclude":["green_nut"],"keep":[],"destinations":null}

입력: "망치 집어줘"
출력: {"action":"sort","primary_criteria":null,"targets":["tool_hammer"],"exclude":[],"keep":[],"destinations":null}

입력: "빨간 볼트 잡아줘"
출력: {"action":"sort","primary_criteria":null,"targets":["red_bolt"],"exclude":[],"keep":[],"destinations":null}

입력: "드라이버 들어줘"
출력: {"action":"sort","primary_criteria":null,"targets":["tool_driver"],"exclude":[],"keep":[],"destinations":null}

입력: "정지" 또는 "스톱"
출력: {"action":"stop","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "오늘 날씨 어때?"
출력: {"action":"info","info_type":"weather","info_query":"","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "서울 날씨 알려줘"
출력: {"action":"info","info_type":"weather","info_query":"Seoul","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "지금 몇 시야?"
출력: {"action":"info","info_type":"time","info_query":"","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "안녕 두비야"
출력: {"action":"info","info_type":"greeting","info_query":"","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "너 뭐 할 수 있어?"
출력: {"action":"info","info_type":"identity","info_query":"","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "노래 틀어줘"
출력: {"action":"reject","reason":"out_of_scope","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null}

입력: "내일 점심 메뉴 뭐야?"
출력: {"action":"reject","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null,"reason":"out_of_scope"}

입력: "오늘 날씨 어때"
출력: {"action":"reject","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null,"reason":"out_of_scope"}

입력: "노래 틀어줘"
출력: {"action":"reject","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null,"reason":"out_of_scope"}

입력: "어쩌고저쩌고 (의미 불명)"
출력: {"action":"reject","primary_criteria":null,"targets":[],"exclude":[],"keep":[],"destinations":null,"reason":"out_of_scope"}

JSON만 출력. 추가 설명·주석 금지.
"""


# STT 도메인 특화 오인식 정규화 — STT prompt biasing이 1차 방어선이지만,
# 변형 발화나 환경 노이즈로 여전히 발생할 수 있는 패턴을 사후 보정.
# 순서: 긴 패턴 먼저 (예: "몽키 스패너" 처리 후 "스패너" 단독 처리).
TRANSCRIPT_SUBSTITUTIONS = [
    # wake word 변형 (biasing으로 대부분 해결됐지만 백업)
    ("두피야", "두비야"), ("두리야", "두비야"),
    ("투비야", "두비야"), ("도비야", "두비야"), ("투기야", "두비야"),
    # 몽키스패너 변형 — 모두 '몽키'로 통일
    ("몽키스패너", "몽키"), ("몽키스페너", "몽키"), ("몽키 스패너", "몽키"),
    ("스패너", "몽키"),
    # 옛 공구명
    ("펜치", "플라이어"),
    # 너트 오인식
    ("노트", "너트"), ("넙트", "너트"),
    # 볼트 오인식 (보트는 단독 단어로만 — 다른 단어 침범 안 함, 도메인 narrow)
    ("보트", "볼트"), ("포트", "볼트"), ("보드", "볼트"),
    # 카테고리/색상 오인식
    ("공부해", "공구"), ("공고", "공구"),
    ("빨강색", "빨간색"), ("파랑색", "파란색"),
]


def normalize_transcript(text: str) -> str:
    """STT 출력의 도메인 오인식을 정규화. 변환된 텍스트 반환.

    Why: STT prompt biasing이 1차 해결하지만 wake word 변형이나 모호한
    발화에서 여전히 노트/보트/스패너 등이 등장 가능. 확정적 치환으로 LLM이
    의미 회복하기 전에 정규화.
    """
    result = text
    for wrong, right in TRANSCRIPT_SUBSTITUTIONS:
        result = result.replace(wrong, right)
    return result


def parse_command(raw_text: str) -> dict:
    normalized = normalize_transcript(raw_text)
    if normalized != raw_text:
        print(f"[command_parser] transcript normalized: {raw_text!r} → {normalized!r}")

    client = OpenAI()
    response = client.chat.completions.create(
        model="gpt-4o",
        temperature=0.1,
        response_format={"type": "json_object"},
        messages=[
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": normalized},
        ],
    )
    llm_payload = json.loads(response.choices[0].message.content)

    return {
        "topic": "/system/command",
        "command_id": f"cmd_{uuid.uuid4().hex[:4]}",
        "raw_text": normalized,
        **llm_payload,
    }


if __name__ == "__main__":
    test_cases = [
        "모양에 따라 볼트, 너트를 각각 정리해주고 공구 또한 공구통에 정리해줘.",
        "두피야 빨간 노트 정리해줘",   # 너트 오인식 + wake word 변형
        "투비야 보트 두 개 남기고 정리해줘",  # 볼트 오인식 + wake word 변형
        "두비야 스패너 정리해줘",       # 몽키스패너 줄임말
        "두비야 펜치 잡아줘",           # 옛 공구명
    ]
    for tc in test_cases:
        print(f"\n입력: {tc}")
        payload = parse_command(tc)
        print(json.dumps(payload, indent=2, ensure_ascii=False))
