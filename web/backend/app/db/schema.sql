-- ============================================================================
-- [파일 역할]    PC 3 1단계 테이블·뷰·인덱스와 제약을 정의합니다.
-- [소속 파트]    web/backend
-- [핵심 로직]    STRICT 테이블과 FK로 사건·이력·증빙 정합성을 유지합니다.
-- [입출력 계약]
--   - Input: 새 SQLite DB 또는 앞서 만든 1단계 DB
--   - Output: 5개 테이블, 조회 뷰, 조회 인덱스
-- [의존성/참고]  SQLite 3.37 이상, 인터페이스 계약 §1.3
-- ============================================================================
-- PC 3 baseline, SQLite >= 3.37. Reapplying adds missing schema objects.
-- Set foreign_keys and busy_timeout on every application connection.
PRAGMA foreign_keys = ON;
PRAGMA journal_mode = WAL;
PRAGMA busy_timeout = 1000;

BEGIN IMMEDIATE;
CREATE TABLE IF NOT EXISTS operators (
    operator_id   TEXT PRIMARY KEY,
    username      TEXT NOT NULL UNIQUE,
    password_hash TEXT NOT NULL,
    role          TEXT NOT NULL DEFAULT 'OPERATOR' CHECK (role IN ('OPERATOR', 'ADMIN')),
    last_login_at TEXT,
    session_token TEXT
) STRICT;

CREATE TABLE IF NOT EXISTS events (
    event_id          TEXT PRIMARY KEY CHECK (length(event_id) > 0),
    segment_id        TEXT NOT NULL DEFAULT 'POC-SEG-01',
    map_version       TEXT NOT NULL,
    robot_id          TEXT CHECK (robot_id IN ('R1', 'R2')),
    event_type        TEXT NOT NULL CHECK (event_type IN ('ACCIDENT', 'NEAR_MISS')),
    timestamp         TEXT NOT NULL,
    map_x             REAL,
    map_y             REAL,
    map_yaw           REAL,
    confidence        REAL CHECK (confidence BETWEEN 0 AND 1),
    decision_reason   TEXT NOT NULL,
    risk_state        TEXT NOT NULL DEFAULT 'UNKNOWN',
    warning_status    TEXT NOT NULL DEFAULT 'UNKNOWN',
    person_count      INTEGER CHECK (person_count BETWEEN 0 AND 5),
    evacuation_status TEXT NOT NULL DEFAULT 'PENDING',
    operator_id       TEXT REFERENCES operators(operator_id),
    approval_time     TEXT,
    resolution        TEXT NOT NULL DEFAULT 'OPEN',
    CHECK ((map_x IS NULL AND map_y IS NULL AND map_yaw IS NULL)
        OR (map_x IS NOT NULL AND map_y IS NOT NULL AND map_yaw IS NOT NULL)),
    CHECK (approval_time IS NULL OR operator_id IS NOT NULL)
) STRICT;

CREATE TABLE IF NOT EXISTS event_history (
    history_id    INTEGER PRIMARY KEY,
    event_id      TEXT NOT NULL REFERENCES events(event_id),
    entry_type    TEXT NOT NULL CHECK (entry_type IN (
        'INCIDENT', 'FSM_TRANSITION', 'WARNING', 'EVADE_SIGNAL', 'PERSON_COUNT',
        'MISSION_ACK', 'SNAPSHOT', 'OPERATOR_ACTION', 'SAFE_HOLD'
    )),
    timestamp     TEXT NOT NULL,
    received_at   TEXT NOT NULL,
    robot_id      TEXT CHECK (robot_id IN ('R1', 'R2')),
    operator_id   TEXT,
    payload_json  TEXT NOT NULL DEFAULT '{}' CHECK (
        json_valid(payload_json) AND json_type(payload_json) = 'object'
    ),
    UNIQUE (event_id, history_id),
    CHECK (entry_type <> 'OPERATOR_ACTION' OR operator_id IS NOT NULL)
) STRICT;

CREATE TABLE IF NOT EXISTS event_snapshots (
    snapshot_id     INTEGER PRIMARY KEY,
    event_id        TEXT NOT NULL,
    history_id      INTEGER NOT NULL UNIQUE,
    robot_id        TEXT NOT NULL CHECK (robot_id IN ('R1', 'R2')),
    map_x           REAL NOT NULL,
    map_y           REAL NOT NULL,
    map_yaw         REAL NOT NULL,
    confidence      REAL NOT NULL CHECK (confidence BETWEEN 0 AND 1),
    decision_reason TEXT NOT NULL,
    evidence_ref    TEXT NOT NULL UNIQUE CHECK (length(evidence_ref) > 0),
    jpeg            BLOB NOT NULL CHECK (length(jpeg) > 0),
    FOREIGN KEY (event_id, history_id) REFERENCES event_history(event_id, history_id)
) STRICT;

CREATE TABLE IF NOT EXISTS downtime_logs (
    log_id     INTEGER PRIMARY KEY,
    robot_id   TEXT NOT NULL CHECK (robot_id IN ('R1', 'R2')),
    event_id   TEXT REFERENCES events(event_id),
    reason     TEXT NOT NULL CHECK (reason IN ('CHARGING', 'COMM_LOSS', 'SENSOR_FAULT', 'SAFE_HOLD')),
    start_time TEXT NOT NULL,
    end_time   TEXT CHECK (end_time IS NULL OR end_time >= start_time)
) STRICT;

CREATE INDEX IF NOT EXISTS events_recent ON events(timestamp DESC, event_id);
CREATE INDEX IF NOT EXISTS history_timeline ON event_history(event_id, timestamp, history_id);
CREATE INDEX IF NOT EXISTS snapshots_event ON event_snapshots(event_id, snapshot_id);
CREATE INDEX IF NOT EXISTS downtime_recent ON downtime_logs(start_time DESC, log_id);
CREATE UNIQUE INDEX IF NOT EXISTS downtime_open_reason ON downtime_logs(robot_id, reason)
    WHERE end_time IS NULL;

-- SRD event summary exposes the latest evidence reference; detail lists all snapshots.
CREATE VIEW IF NOT EXISTS events_with_evidence AS
SELECT e.*, (
    SELECT s.evidence_ref FROM event_snapshots AS s
    WHERE s.event_id = e.event_id ORDER BY s.snapshot_id DESC LIMIT 1
) AS evidence_ref
FROM events AS e;
COMMIT;
