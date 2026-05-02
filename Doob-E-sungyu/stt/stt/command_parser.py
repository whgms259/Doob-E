import json
import uuid
from pathlib import Path

from dotenv import load_dotenv
from openai import OpenAI

load_dotenv(Path(__file__).parent / ".env")

system_prompt = """
너는 두산 M0609 로봇 팔 시스템의 메인 커맨더야.
사용자의 텍스트(STT) 의도를 분석하여, 로봇 제어부가 즉시 실행할 수 있는 JSON 명령(Command)을 반환해.

[명령 파싱 규칙]
1. action: "sort"(분류 및 정리), "clear"(특정 물건 치우기/남기기), "stop"(작업 중지) 중 하나를 선택.
2. primary_criteria: 전체 작업에 단일 기준이 명확할 때만 "shape"(모양), "color"(색상), "name"(종류/공구명) 중 하나를 선택. 대상별 기준이 다르면 "mixed". 명시적인 기준이 없다면 null.
3. targets: 작업 대상. 기본 카테고리인 "bolt", "nut", "tool"을 배열로 담거나, 특정 물건 지시일 경우 구체적 라벨명을 담음.
   - 부품 라벨 규칙: <색상>_<모양>_<종류> (예: red_hexagon_bolt)
   - 공구 라벨 규칙: tool_<이름> (예: tool_wrench)
4. rules: 대상별 정리 규칙. 각 대상 category에 대해 criteria 배열과 required_pose를 반드시 담음.
   - "너트": {"criteria": ["color", "shape"], "required_pose": "lying"}
   - "볼트": {"criteria": ["color"], "required_pose": "lying"}
   - "공구": {"criteria": ["name"], "required_pose": "lying"}
   - 사용자가 "작업대 위 공구 전부"처럼 말하면 targets는 ["nut", "bolt", "tool"], scope는 "workbench".
5. destinations: 분류 기준에 따른 목적지(Box) 매핑 규칙 (미리 티칭된 좌표용).
   - primary_criteria가 "shape"일 때 매핑: {"square": "box_A", "triangle": "box_B", "hexagon": "box_C", "cross": "box_D", "tool": "toolbox_main"}
   - primary_criteria가 "color"일 때 매핑: {"red": "box_A", "blue": "box_B", "green": "box_C", "yellow": "box_D", "tool": "toolbox_main"}
   - primary_criteria가 "mixed"이면 대상별 규칙 기반으로 destinations를 중첩 객체로 둠. 예: {"nut": {"by": ["color", "shape"]}, "bolt": {"by": ["color"]}, "tool": {"by": ["name"]}}
   - 단일 목적지나 해당사항이 없을 경우 null.

[출력 JSON 구조]
{
  "action": "...",
  "scope": "workbench | null",
  "primary_criteria": "...",
  "targets": ["..."],
  "rules": {
    "nut": {"criteria": ["color", "shape"], "required_pose": "lying"},
    "bolt": {"criteria": ["color"], "required_pose": "lying"},
    "tool": {"criteria": ["name"], "required_pose": "lying"}
  },
  "destinations": { ... }
}
"""


def parse_command(raw_text: str) -> dict:
    client = OpenAI()
    response = client.chat.completions.create(
        model="gpt-4o",
        temperature=0.1,
        response_format={"type": "json_object"},
        messages=[
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": raw_text},
        ],
    )
    llm_payload = json.loads(response.choices[0].message.content)

    return {
        "topic": "/system/command",
        "command_id": f"cmd_{uuid.uuid4().hex[:4]}",
        "raw_text": raw_text,
        **llm_payload,
    }


if __name__ == "__main__":
    dummy_stt = "모양에 따라 볼트, 너트를 각각 정리해주고 공구 또한 공구통에 정리해줘."
    payload = parse_command(dummy_stt)
    print(json.dumps(payload, indent=2, ensure_ascii=False))
