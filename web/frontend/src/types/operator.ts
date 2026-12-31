/**
 * [파일 역할]    관제 화면에 필요한 1단계 API 응답과 조작 타입입니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    사건 조회, 운영자 세션, 감시 공백의 필드 계약을 명시합니다.
 * [입출력 계약]
 *   - Input: 인증·사건·감시 공백 REST 응답
 *   - Output: 관제 React 컴포넌트의 TypeScript 타입
 * [의존성/참고]  인터페이스 계약 §3.3, PC 3 SQLite 스키마
 */

export type Operator = {
  operator_id: string;
  username: string;
  demo?: boolean;
};

export type OperatorAction = 'evacuation-confirm' | 'handover' | 'close' | 'safe-hold' | 'recover';
type EvacuationStatus = 'PENDING' | 'CONFIRMED' | 'HANDED_OVER';

export type EventSummary = {event_id: string};

export type EventHistory = {
  history_id: number;
  entry_type: string;
  timestamp: string;
  robot_id: string | null;
  operator_id: string | null;
  evidence_ref: string | null;
  payload: {message?: string; note?: string};
};

export type EventDetail = EventSummary & {
  event_type: 'ACCIDENT' | 'NEAR_MISS';
  resolution: 'OPEN' | 'CLOSE_APPROVED';
  evacuation_status: EvacuationStatus;
  safe_hold_active: boolean;
  person_count: number | null;
  map_x: number | null;
  map_y: number | null;
  map_yaw: number | null;
  evidence_ref: string | null;
  history: EventHistory[];
};

export type Downtime = {
  log_id: number;
  robot_id: string;
  reason: 'CHARGING' | 'COMM_LOSS' | 'SENSOR_FAULT' | 'SAFE_HOLD';
  start_time: string;
  end_time: string | null;
};
