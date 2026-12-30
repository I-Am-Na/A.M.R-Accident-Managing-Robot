"""
===============================================================================
[파일 역할]    PC 3 로컬 실행 설정을 선언합니다.
[소속 파트]    web/backend
[핵심 로직]    경로와 환경 변수로 DB 및 데모를 구성합니다.
[입출력 계약]
  - Input: AMR_DB, AMR_DEMO 환경 변수
  - Output: DB 경로, 데모 플래그, 세션 설정
[의존성/참고]  Python 표준 라이브러리
===============================================================================
"""

import os
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[2]
FRONTEND = BACKEND.parent / "frontend"
SCHEMA = BACKEND / "app" / "db" / "schema.sql"
DEMO_EVIDENCE = SCHEMA.with_name("demo-evidence.jpg")
DATABASE = Path(os.environ.get("AMR_DB", BACKEND / "data" / "pc3.db"))
DEMO = os.environ.get("AMR_DEMO") == "1"
COOKIE = "amr_session"
SESSION_SECONDS = 8 * 60 * 60

def valid_operator_password(password: str, *, allow_demo_pin: bool = False) -> bool:
    """일반 비밀번호와 로컬 데모 전용 숫자 PIN의 형식을 검사합니다."""
    return 12 <= len(password) <= 256 or (
        allow_demo_pin and len(password) == 4 and password.isascii() and password.isdecimal()
    )
