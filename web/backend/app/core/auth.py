"""
===============================================================================
[파일 역할]    비밀번호 해시와 운영자 세션 검증을 담당합니다.
[소속 파트]    web/backend
[핵심 로직]    쿠키 만료 검사 및 운영자 조회
[입출력 계약]
  - Input: 세션 쿠키와 운영자 테이블
  - Output: 인증 사용자 정보 또는 HTTP 401
[의존성/참고]  FastAPI, SQLite, 인터페이스 계약 §3.3
===============================================================================
"""

import hashlib
import time

from fastapi import HTTPException, Request

from app.core.settings import COOKIE
from app.db.database import connect


def password_hash(password, salt):
    """계정별 salt로 scrypt를 실행해 비밀번호 검증용 해시를 반환합니다."""
    return hashlib.scrypt(password.encode(), salt=bytes.fromhex(salt), n=16384, r=8, p=1).hex()


def digest(token):
    """DB에 저장할 세션 토큰의 해시를 계산합니다."""
    return hashlib.sha256(token.encode()).hexdigest()


def operator(request: Request):
    """쿠키 만료와 저장된 토큰 해시를 검증하고 실패 시 401을 반환합니다."""
    token = request.cookies.get(COOKIE, "")
    expiry, _, _ = token.partition(".")
    if not expiry.isascii() or not expiry.isdecimal() or len(expiry) > 12 or int(expiry) <= time.time():
        raise HTTPException(401, "로그인이 필요합니다.")
    with connect() as db:
        row = db.execute(
            "SELECT operator_id, username, role FROM operators WHERE session_token = ?", (digest(token),)
        ).fetchone()
    if not row:
        raise HTTPException(401, "세션이 만료되었습니다.")
    return dict(row)
