/**
 * [파일 역할]    관제 세션과 화면 상태를 관리하는 React 진입점입니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    인증 후 관제 데이터를 조회하고 알림·재시도를 반영하며, 조작과 조회 결과를 구분합니다.
 * [입출력 계약]
 *   - Input: 운영자 입력, 사건 선택, 조작 요청
 *   - Output: /api/auth, /api/events, /api/operator, /api/downtime
 * [의존성/참고]  React, React DOM, 인터페이스 계약 §3.3
 */

import {useCallback, useEffect, useRef, useState} from 'react';
import {createRoot} from 'react-dom/client';
import {ApiError, api} from './services/api';
import {Dashboard} from './components/Dashboard';
import type {Downtime, EventDetail, EventSummary, Operator, OperatorAction} from './types/operator';
import './styles.css';

const eventUrl = (id: string) => '/api/events/' + encodeURIComponent(id);

/** 계정 입력을 브라우저 폼에서 받아 비밀번호를 화면이나 저장소에 보관하지 않습니다. */
type Credentials = {username: string; password: string};
type ActionResult = {message: string};

function LoginForm({busy, error, onLogin}: {
  busy: boolean;
  error: string;
  onLogin: (credentials: Credentials) => void;
}) {
  return <main id="login-panel" className="panel">
    <h2>관제 로그인</h2>
    <form id="login-form" onSubmit={event => {
      event.preventDefault();
      const form = event.currentTarget;
      const data = new FormData(form);
      const credentials = {username: String(data.get('username')), password: String(data.get('password'))};
      form.reset();
      onLogin(credentials);
    }}>
      <label>계정<input name="username" required maxLength={128} autoComplete="username" /></label>
      <label>비밀번호<input name="password" type="password" required maxLength={256} autoComplete="current-password" /></label>
      <button disabled={busy}>로그인</button>
    </form>
    {error && <p id="login-error" role="alert">{error}</p>}
  </main>;
}

/** 인증 상태와 읽기·쓰기 요청을 직렬로 관리합니다. */
function App() {
  const [account, setAccount] = useState<Operator | null>(null);
  const [loading, setLoading] = useState(true);
  const [busy, setBusy] = useState(false);
  const [events, setEvents] = useState<EventSummary[]>([]);
  const [event, setEvent] = useState<EventDetail | null>(null);
  const [downtime, setDowntime] = useState<Downtime[]>([]);
  const [notice, setNotice] = useState('');
  const [refreshError, setRefreshError] = useState('');
  const pending = useRef(false);
  const retryId = useRef<string | undefined>(undefined);
  const [updateVersion, setUpdateVersion] = useState(0);
  const handledVersion = useRef(0);
  const onEventUpdate = useCallback(() => setUpdateVersion(version => version + 1), []);

  function clearSession() {
    retryId.current = undefined;
    handledVersion.current = updateVersion;
    setAccount(null);
    setEvents([]);
    setEvent(null);
    setDowntime([]);
    setRefreshError('');
  }

  async function run(operation: () => Promise<void>, {keepNotice = false} = {}) {
    if (pending.current) return;
    pending.current = true;
    setBusy(true);
    if (!keepNotice) setNotice('');
    try {
      await operation();
    } catch (error) {
      if (error instanceof ApiError && error.status === 401) clearSession();
      setNotice(error instanceof Error ? error.message : '요청을 처리할 수 없습니다.');
    } finally {
      pending.current = false;
      setBusy(false);
    }
  }

  async function refreshEvents(selected?: string) {
    const list = await api<EventSummary[]>('/api/events');
    const id = list.find(item => item.event_id === selected)?.event_id ?? list[0]?.event_id;
    await loadDetail(id);
    setEvents(list);
  }

  async function openConsole(user: Operator) {
    setAccount(user);
    await reloadDetail(undefined, true);
  }

  useEffect(() => {
    run(async () => {
      try {
        const user = await api<Operator>('/api/auth/session').catch(error => {
          if (error instanceof ApiError && error.status === 401) return null;
          throw error;
        });
        if (user) await openConsole(user);
      } finally {
        setLoading(false);
      }
    });
  }, []);

  /** 두 조회가 성공한 뒤에만 선택 사건과 공백을 동시에 갱신합니다. */
  async function loadDetail(id?: string) {
    const [detail, gaps] = await Promise.all([
      id ? api<EventDetail>(eventUrl(id)) : Promise.resolve(null),
      api<Downtime[]>('/api/downtime'),
    ]);
    setEvent(detail);
    setDowntime(gaps);
  }

  async function reloadDetail(id?: string, includeList = false) {
    try {
      if (includeList) await refreshEvents(id);
      else await loadDetail(id);
      retryId.current = undefined;
      setRefreshError('');
    } catch (error) {
      if (error instanceof ApiError && error.status === 401) throw error;
      retryId.current = id;
      setRefreshError('사건 또는 감시 공백을 불러오지 못했습니다.');
    }
  }

  useEffect(() => {
    if (!account || busy || pending.current || handledVersion.current === updateVersion) return;
    // 조작 도중 수신된 알림은 놓치지 않고, 여러 알림은 마지막 버전까지 한 번에 조회합니다.
    handledVersion.current = updateVersion;
    run(() => reloadDetail(retryId.current ?? event?.event_id, true), {keepNotice: true});
  }, [account, busy, event?.event_id, updateVersion]);

  function sendAction(action: OperatorAction) {
    if (!event || !account) return;
    return run(async () => {
      const id = event.event_id;
      const result = await api<ActionResult>('/api/operator/' + action, {
        event_id: id, operator_id: account.operator_id, note: '',
      }).catch(async error => {
        if (error instanceof ApiError && error.status === 409) await reloadDetail(id);
        throw error;
      });
      setNotice(result.message);
      await reloadDetail(id);
    });
  }

  return <>
    <header>
      <div><small>A.M.R. / SYSTEM MONITORING</small><h1>관제 콘솔</h1></div>
      {account && <div className="actions">
        <span className="badge">{account.username}{account.demo ? ' · 모의 운용' : ' · 로봇 미연결'}</span>
        <button disabled={busy} onClick={() => run(async () => { await api('/api/auth/logout', {}); clearSession(); })}>로그아웃</button>
      </div>}
    </header>
    {loading ? <main role="status">세션 확인 중</main> : account ? (
      <Dashboard demo={Boolean(account.demo)} event={event} events={events} downtime={downtime} busy={busy}
        notice={notice} refreshError={refreshError} onAction={sendAction} onEventUpdate={onEventUpdate}
        onDemo={() => run(async () => {
          const result = await api<EventSummary>('/api/demo/events', {});
          await reloadDetail(result.event_id, true);
        })}
        onRetryDetail={() => run(() => reloadDetail(retryId.current ?? event?.event_id, true), {keepNotice: true})}
        onStart={() => run(async () => {
          const result = await api<ActionResult>('/api/operator/start-patrol', {
            event_id: event?.event_id ?? null, operator_id: account.operator_id, note: '',
          });
          setNotice(result.message);
        })}
        onSelect={id => run(() => reloadDetail(id))} />
    ) : <LoginForm busy={busy} error={notice} onLogin={data => run(async () => openConsole(await api<Operator>('/api/auth/login', data)))} />}
  </>;
}

const root = document.getElementById('root');
if (!root) throw new Error('관제 화면을 표시할 요소가 없습니다.');
createRoot(root).render(<App />);
