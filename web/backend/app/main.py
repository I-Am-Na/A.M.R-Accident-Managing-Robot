"""
===============================================================================
[파일 역할]    PC 3 FastAPI 진입점입니다.
[소속 파트]    web/backend
[핵심 로직]    SQLite 초기화 후 정적 UI와 관제 REST를 같은 출처로 제공합니다.
[입출력 계약]
  - Input: 브라우저 HTTP 요청
  - Output: 관제 HTML과 REST 응답
[의존성/참고]  FastAPI, app.api.routes, app.db.database
===============================================================================
"""

from contextlib import asynccontextmanager

from fastapi import FastAPI, HTTPException, Response
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from app.api.routes import router
from app.core.settings import FRONTEND
from app.db.database import init_database
from app.ws.robot_test import router as test_ws_router


@asynccontextmanager
async def lifespan(app):
    """요청 처리 전에 DB 스키마와 초기 계정을 준비합니다."""
    init_database()
    yield


app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
app.include_router(router)
app.include_router(test_ws_router)
app.mount("/assets", StaticFiles(directory=FRONTEND / "dist" / "assets", check_dir=False), name="frontend-assets")


@app.middleware("http")
async def prevent_api_cache(request, call_next):
    """교차 출처 POST를 거절하고 관제 API 응답의 캐싱을 막습니다."""
    origin = request.headers.get("origin")
    if request.method == "POST" and origin and origin != str(request.base_url).rstrip("/"):
        return Response(status_code=403)
    response = await call_next(request)
    if request.url.path.startswith("/api/"):
        response.headers["Cache-Control"] = "no-store"
    return response


@app.get("/")
def home():
    """같은 출처의 브라우저 관제 화면을 제공합니다."""
    entry = FRONTEND / "dist" / "index.html"
    if not entry.is_file():
        raise HTTPException(503, "web/frontend에서 npm ci와 npm run build를 먼저 실행하세요.")
    return FileResponse(entry, headers={"Cache-Control": "no-cache"})
