/**
 * [파일 역할]    브라우저의 관제 REST 요청을 처리합니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    동일 출처 세션 쿠키로 JSON 요청을 보내고 HTTP 오류를 전달합니다.
 * [입출력 계약]
 *   - Input: 관제 API 경로, 선택 JSON 요청 본문
 *   - Output: JSON 응답 또는 상태 코드가 있는 오류
 * [의존성/참고]  Fetch API, 인터페이스 계약 §3.3
 */

/** HTTP 상태를 유지해 인증 실패와 조회 실패를 구분합니다. */
export class ApiError extends Error {
  constructor(message: string, readonly status: number) {
    super(message);
  }
}

/** 본문이 있으면 POST, 없으면 GET으로 요청합니다. */
export async function api<Result>(url: string, body?: object): Promise<Result> {
  const response = await fetch(url, body === undefined ? {} : {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body),
  });
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw new ApiError(
      typeof error.detail === 'string' ? error.detail : '요청을 처리할 수 없습니다.',
      response.status,
    );
  }
  return response.json();
}
