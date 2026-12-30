"""
===============================================================================
[파일 역할]    PC 3 로컬 실행 설정을 선언합니다.
[소속 파트]    web/backend
[핵심 로직]    경로와 환경 변수로 DB를 구성합니다.
[입출력 계약]
  - Input: AMR_DB 환경 변수
  - Output: DB 경로와 세션 설정
[의존성/참고]  Python 표준 라이브러리
===============================================================================
"""

import os
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[2]
FRONTEND = BACKEND.parent / "frontend"
SCHEMA = BACKEND / "app" / "db" / "schema.sql"
DATABASE = Path(os.environ.get("AMR_DB", BACKEND / "data" / "pc3.db"))
COOKIE = "amr_session"
SESSION_SECONDS = 8 * 60 * 60

def valid_operator_password(password: str) -> bool:
    """운영자 비밀번호 길이를 검증합니다."""
    return 12 <= len(password) <= 256
