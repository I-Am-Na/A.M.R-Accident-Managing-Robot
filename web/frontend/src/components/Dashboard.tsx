/**
 * [파일 역할]    인증된 운영자의 관제 패널과 사건 타임라인을 렌더링합니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    로봇 상태 구독과 연결 복구, 사건 알림 전달, 사건 이력·증빙 표시를 처리합니다.
 * [입출력 계약]
 *   - Input: 사건 요약·이력·증빙, 운영자·감시 공백
 *   - Output: 사건 선택과 운영자 조작 콜백
 * [의존성/참고]  React, 인터페이스 계약 §3.3
 */

import {useEffect, useState} from 'react';
import type {Downtime, EventDetail, EventSummary, OperatorAction} from '../types/operator';

const clock = new Intl.DateTimeFormat('ko-KR', {
  timeZone: 'Asia/Seoul', dateStyle: 'short', timeStyle: 'medium',
});
const actions: [OperatorAction, string, EventDetail['evacuation_status'] | null][] = [
  ['evacuation-confirm', '대피 확인', 'PENDING'],
  ['handover', '인계 기록', 'CONFIRMED'],
  ['close', '종료 승인', 'HANDED_OVER'],
  ['safe-hold', 'SAFE_HOLD', null],
];

/** 시간순 DB 기록과 같은 사건의 증빙 링크를 표시합니다. */
function Timeline({event, onEvidence}: {event: EventDetail | null; onEvidence: (ref: string) => void}) {
  return <section className="panel">
    <div className="heading"><h2>사건 타임라인</h2><small>{event?.event_id}</small></div>
    <ol className="timeline" aria-live="polite">
      {event?.history.map(item => <li key={item.history_id}>
        <time dateTime={item.timestamp}>{clock.format(new Date(item.timestamp))}</time>
        <div>
          <strong>{item.payload.message || item.entry_type}</strong>
          <small className="meta">{[item.robot_id, item.operator_id, item.payload.note].filter(Boolean).join(' · ')}</small>
          {item.evidence_ref && <a className="meta" href={item.evidence_ref} onClick={click => {
            click.preventDefault();
            if (item.evidence_ref) onEvidence(item.evidence_ref);
          }}>증빙 보기</a>}
        </div>
      </li>)}
    </ol>
  </section>;
}

/** 영상 슬롯을 선택합니다. 스트림 연결 전에는 연결 상태를 명시합니다. */
function VideoPanel() {
  const [robot, setRobot] = useState('R1');
  return <section className="panel">
    <div className="heading"><h2>현장 영상</h2><div className="tabs" role="group" aria-label="영상 선택">
      {['R1', 'R2'].map(id => <button key={id} aria-pressed={id === robot} onClick={() => setRobot(id)}>{id}</button>)}
    </div></div>
    <div className="feed" aria-live="polite">{robot} 영상 대기 · 스트림 미연결</div>
    <small>선택 로봇 1대 표시</small>
  </section>;
}

/** 사건 패널과 타임라인이 동일한 증빙 선택을 공유합니다. */
type CaseProps = {
  demo: boolean;
  onDemo: () => void;
  event: EventDetail | null;
  events: EventSummary[];
  busy: boolean;
  refreshError: string;
  onRetryDetail: () => void;
  onAction: (action: OperatorAction) => void;
  onSelect: (id: string) => void;
};

function CasePanels({demo, onDemo, event, events, busy, refreshError, onRetryDetail, onAction, onSelect}: CaseProps) {
  const [evidence, setEvidence] = useState<string | null>(null);
  const held = event?.safe_hold_active;
  const status = !event ? '' : held ? '관제 정지 · 로봇 정지 미확인' :
    event.resolution === 'CLOSE_APPROVED' ? '종료 승인 · 복귀 미확인' :
      ({PENDING: '대응 중', CONFIRMED: '대피 확인', HANDED_OVER: '인계 완료'}[event.evacuation_status] || event.evacuation_status);
  return <>
    <section className="panel">
      <div className="heading"><h2>{event ? '사건 ' + event.event_id : '사건 없음'}</h2><span id="event-status">{status}</span></div>
      <label htmlFor="event-picker" className="muted">사건 선택</label>{' '}
      <select id="event-picker" value={event?.event_id || ''} disabled={busy || !events.length}
        onChange={change => onSelect(change.target.value)}>
        {!events.length && <option value="">사건 없음</option>}
        {events.map(item => <option key={item.event_id}>{item.event_id}</option>)}
      </select>
      {event && <p className="muted">{event.event_type}
        {' · 현장 인원 '}{event.person_count == null ? '미확인' : event.person_count + '명'}</p>}
      {event?.evidence_ref && <div id="evidence">
        <button onClick={() => setEvidence(evidence ? null : event.evidence_ref)} aria-expanded={Boolean(evidence)}>증빙 스냅샷</button>
        {evidence && <><img src={evidence} alt="선택 사건의 증빙 이미지" /><small>{event.event_id}</small></>}
      </div>}
      <div className="actions">
        {actions.map(([action, label, state]) => <button key={action}
          className={action === 'safe-hold' ? 'danger' : undefined}
          disabled={busy || Boolean(refreshError) || event?.resolution !== 'OPEN' || held || (state !== null && event.evacuation_status !== state)}
          onClick={() => onAction(action)}>{label}</button>)}
        {held && event.resolution === 'OPEN' && <button disabled={busy || Boolean(refreshError)}
          onClick={() => onAction('recover')}>관제 정지 해제</button>}
        {demo && <button disabled={busy} onClick={onDemo}>모의 사건 추가</button>}
      </div>
      {refreshError && <div className="actions">
        <span role="status">{refreshError}</span>
        <button disabled={busy} onClick={onRetryDetail}>관제 데이터 다시 불러오기</button>
      </div>}
    </section>
    <Timeline event={event} onEvidence={setEvidence} />
  </>;
}

/** 실제 서버에서 조회한 사건 좌표·타임라인·감시 공백을 표시합니다. */
export function Dashboard({downtime, onStart, onEventUpdate, notice, ...caseProps}: CaseProps & {
  downtime: Downtime[];
  onStart: () => void;
  onEventUpdate: () => void;
  notice: string;
}) {
  const {busy, demo, event} = caseProps;
  const [robotStates, setRobotStates] = useState<Partial<Record<'R1' | 'R2', string>>>({});
  const [socketClosed, setSocketClosed] = useState(false);
  const [connectionAttempt, setConnectionAttempt] = useState(0);
  useEffect(() => {
    if (!demo) return;
    const url = new URL('/ws/dashboard', window.location.href);
    url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
    const socket = new WebSocket(url);
    socket.onopen = () => {
      // 연결이 끊긴 사이에 누락된 사건과 증빙을 REST로 보충합니다.
      if (connectionAttempt > 0) onEventUpdate();
    };
    socket.onmessage = frame => {
      const report = JSON.parse(frame.data);
      if (report.type === 'fsm_transition' || report.type === 'alert_snapshot') {
        if (typeof report.event_id === 'string') onEventUpdate();
        return;
      }
      if (report.type !== 'robot_state_update' || (report.robot_id !== 'R1' && report.robot_id !== 'R2')) return;
      const robot: 'R1' | 'R2' = report.robot_id;
      const state: unknown = report.state;
      if (report.connected === false) {
        setRobotStates(states => {
          const next = {...states};
          delete next[robot];
          return next;
        });
      } else if (typeof state === 'string') {
        setRobotStates(states => states[robot] === state ? states : {...states, [robot]: state});
      }
    };
    socket.onclose = () => {
      setRobotStates({});
      setSocketClosed(true);
    };
    return () => {
      socket.onopen = null;
      socket.onmessage = null;
      socket.onclose = null;
      socket.close();
    };
  }, [demo, connectionAttempt, onEventUpdate]);
  const stateLabel: Record<string, string> = {
    IDLE: '출동 대기', PATROL: '순찰 중', PRECHECK: '출동 전 점검', SAFE_HOLD: '안전 정지',
  };
  const status = (robot: 'R1' | 'R2') => {
    const state = robotStates[robot];
    return state ? stateLabel[state] || state : '상태 미수신';
  };
  return <main id="console">
    <section className="robots" aria-label="로봇 상태">
      <div className="robot"><strong>R1</strong> 전방 감독 <small>· 도메인 3</small><p>{status('R1')}</p></div>
      <div className="robot"><strong>R2</strong> 후방 경계 <small>· 도메인 4</small><p>{status('R2')}</p></div>
    </section>
    {demo && socketClosed && <button onClick={() => {
      setSocketClosed(false);
      setConnectionAttempt(attempt => attempt + 1);
    }}>상태 구독 다시 연결</button>}
    <section className="panel patrol" aria-label="순찰 제어">
      <div className="heading">
        <div><h2>순찰 제어</h2><small>R1·R2가 모두 출동 대기 상태일 때 시작할 수 있습니다.</small></div>
        <button className="primary" disabled={busy || Boolean(caseProps.refreshError) || Boolean(event?.safe_hold_active)} onClick={onStart}>순찰 시작</button>
      </div>
      <output role="status">{notice}</output>
    </section>
    <div className="grid">
      <section className="panel">
        <div className="heading"><h2>공통 지도</h2><small>지도 미연결</small></div>
        <p className="feed" id="map-position">{event?.map_x != null
          ? `사건 좌표 x ${event.map_x} m · y ${event.map_y} m · 방향 ${event.map_yaw} rad`
          : '사건 좌표 없음'}</p>
      </section>
      <VideoPanel />
      <CasePanels key={event?.event_id || 'empty'} {...caseProps} />
      <section className="panel" id="downtime-panel">
        <h2>감시 공백</h2>
        <ul id="downtime-list">
          {downtime.length ? downtime.map(item => <li key={item.log_id}>
            {item.robot_id} · {item.reason === 'SAFE_HOLD' ? 'SAFE_HOLD (관제)' : item.reason} · {item.start_time} · {item.end_time || '진행 중'}
          </li>) : <li>기록 없음</li>}
        </ul>
      </section>
    </div>
  </main>;
}
