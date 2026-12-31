"""
===============================================================================
[파일 역할]    운영자가 로컬 터미널에서 기존 관제 비밀번호를 재설정합니다.
[소속 파트]    web/backend
[핵심 로직]    비밀번호를 검증한 뒤 해시를 교체하고 기존 세션을 폐기합니다.
[입출력 계약]
  - Input: 운영자 계정명, 화면에 표시되지 않는 새 비밀번호 입력
  - Output: 해당 운영자의 새 비밀번호 해시와 세션 무효화
[의존성/참고]  SQLite operators, app.core.auth, 인터페이스 계약 §3.3
===============================================================================
"""

import argparse
from getpass import getpass
import secrets

from app.core.auth import password_hash
from app.core.settings import DATABASE, DEMO, valid_operator_password
from app.db.database import connect


def reset_password(username: str, password: str) -> bool:
    """기존 운영자만 갱신하고, 계정이 없으면 False를 반환합니다."""
    if not valid_operator_password(password, allow_demo_pin=DEMO):
        raise ValueError("데모는 숫자 4자리 또는 12~256자 비밀번호를 입력하세요." if DEMO else "비밀번호는 12~256자로 입력하세요.")
    if not DATABASE.is_file():
        raise ValueError("기존 관제 DB를 찾지 못했습니다. AMR_DB 또는 실행 경로를 확인하세요.")
    salt = secrets.token_hex(16)
    with connect() as db:
        result = db.execute(
            "UPDATE operators SET password_hash = ?, session_token = NULL WHERE username = ?",
            (salt + ":" + password_hash(password, salt), username),
        )
        return result.rowcount == 1


def main():
    """계정명을 받고 입력을 숨긴 채 새 비밀번호를 두 번 확인합니다."""
    parser = argparse.ArgumentParser(description="로컬 관제 운영자 비밀번호 재설정")
    parser.add_argument("username")
    args = parser.parse_args()
    password = getpass("새 비밀번호(데모 숫자 4자리 또는 12자 이상): " if DEMO else "새 비밀번호(12자 이상): ")
    if password != getpass("새 비밀번호 확인: "):
        parser.exit(1, "두 입력이 다릅니다. 비밀번호를 변경하지 않았습니다.\n")
    try:
        updated = reset_password(args.username, password)
    except ValueError as error:
        parser.exit(1, f"{error}\n")
    if not updated:
        parser.exit(1, "해당 운영자 계정이 없습니다.\n")
    print("비밀번호를 재설정했습니다. 새 비밀번호로 로그인하세요.")


if __name__ == "__main__":
    main()
