/**
 * [파일 역할]    관제 세션과 화면 상태를 관리하는 React 진입점입니다.
 * [소속 파트]    web/frontend
 * [핵심 로직]    인증 후 관제 데이터를 조회하고 조작 결과를 서버에서 갱신합니다.
 * [입출력 계약]
 *   - Input: 운영자 입력, 사건 선택, 조작 요청
 *   - Output: /api/auth, /api/events, /api/operator, /api/downtime
 * [의존성/참고]  React, React DOM, 인터페이스 계약 §3.3
 */

import React, {useEffect, useRef, useState} from 'react';
import {createRoot} from 'react-dom/client';
import {api} from './services/api.js';
import {Dashboard} from './components/Dashboard.jsx';
import './styles.css';

const eventUrl = id => '/api/events/' + encodeURIComponent(id);

/** 계정 입력을 브라우저 폼에서 받아 비밀번호를 화면이나 저장소에 보관하지 않습니다. */
function LoginForm({busy, error, onLogin}) {
  return <main id="login-panel" className="panel">
    <h2>관제 로그인</h2>
    <form id="login-form" onSubmit={event => {
      event.preventDefault();
      const form = event.currentTarget;
      const credentials = Object.fromEntries(new FormData(form));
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
  const [account, setAccount] = useState(null);
  const [loading, setLoading] = useState(true);
  const [busy, setBusy] = useState(false);
  const [events, setEvents] = useState([]);
  const [event, setEvent] = useState(null);
  const [downtime, setDowntime] = useState([]);
  const [notice, setNotice] = useState('');
  const pending = useRef(false);

  function clearSession() {
    setAccount(null);
    setEvents([]);
    setEvent(null);
    setDowntime([]);
  }

  async function run(operation) {
    if (pending.current) return;
    pending.current = true;
    setBusy(true);
    setNotice('');
    try {
      await operation();
    } catch (error) {
      if (error.status === 401) clearSession();
      setNotice(error.message);
    } finally {
      pending.current = false;
      setBusy(false);
    }
  }

  async function refreshEvents(selected) {
    const list = await api('/api/events');
    const id = list.some(item => item.event_id === selected) ? selected : list[0]?.event_id;
    const detail = id ? await api(eventUrl(id)) : null;
    setEvents(list);
    setEvent(detail);
  }

  async function openConsole(user) {
    setAccount(user);
    await refreshEvents();
    setDowntime(await api('/api/downtime'));
  }

  useEffect(() => {
    run(async () => {
      try {
        const user = await api('/api/auth/session').catch(error => {
          if (error.status === 401) return null;
          throw error;
        });
        if (user) await openConsole(user);
      } finally {
        setLoading(false);
      }
    });
  }, []);

  function sendAction(action) {
    return run(async () => {
      const id = event.event_id;
      const result = await api('/api/operator/' + action, {
        event_id: id, operator_id: account.operator_id, note: '',
      }).catch(async error => {
        if (error.status === 409) setEvent(await api(eventUrl(id)));
        throw error;
      });
      setNotice(result.message);
      setEvent(await api(eventUrl(id)));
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
      <Dashboard account={account} event={event} events={events} downtime={downtime} busy={busy}
        notice={notice} onAction={sendAction}
        onStart={() => run(async () => {
          const result = await api('/api/operator/start-patrol', {
            event_id: event?.event_id ?? null, operator_id: account.operator_id, note: '',
          });
          setNotice(result.message);
        })}
        onSelect={id => run(async () => setEvent(await api(eventUrl(id))))}
        onDemo={() => run(async () => refreshEvents((await api('/api/demo/events', {})).event_id))} />
    ) : <LoginForm busy={busy} error={notice} onLogin={data => run(async () => openConsole(await api('/api/auth/login', data)))} />}
  </>;
}

createRoot(document.getElementById('root')).render(<App />);
