/**
 * [파일 역할]    React 개발 서버의 API 프록시를 설정합니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    원래 Host를 유지한 채 UI의 API 요청을 로컬 PC 3로 전달합니다.
 * [입출력 계약]
 *   - Input: Vite의 /api, /stream, /ws 요청
 *   - Output: 로컬 FastAPI HTTP 또는 WebSocket
 * [의존성/참고]  Vite, 인터페이스 계약 §3
 */

import {defineConfig} from 'vite';

const target = 'http://127.0.0.1:8000';
export default defineConfig({
  server: {
    host: '127.0.0.1',
    proxy: {
      '/api': {target, changeOrigin: false},
      '/stream': target,
      '/ws': {target, ws: true},
    },
  },
});
