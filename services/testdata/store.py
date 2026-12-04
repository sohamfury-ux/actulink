"""SQLite store for dyno and end-of-line test results, keyed by actuator serial number."""
import json
import os
import sqlite3
import threading
import time
from typing import Dict, Iterator, List, Optional

SCHEMA = """
CREATE TABLE IF NOT EXISTS units (
    serial     TEXT PRIMARY KEY,
    model      TEXT NOT NULL DEFAULT '',
    firmware   TEXT NOT NULL DEFAULT '',
    first_seen REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS results (
    id      INTEGER PRIMARY KEY AUTOINCREMENT,
    serial  TEXT NOT NULL REFERENCES units(serial),
    kind    TEXT NOT NULL CHECK (kind IN ('dyno', 'eol')),
    station TEXT NOT NULL DEFAULT '',
    passed  INTEGER NOT NULL,
    metrics TEXT NOT NULL,
    samples TEXT NOT NULL DEFAULT '[]',
    created REAL NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_results_serial ON results(serial);
"""


class Store:
    def __init__(self, path: Optional[str] = None):
        self._db = sqlite3.connect(path or os.environ.get("ACTULINK_DB", "testdata.db"), check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        self._db.executescript(SCHEMA)
        self._lock = threading.Lock()

    def add_result(self, serial: str, kind: str, passed: bool, metrics: Dict[str, float], station: str = "",
                   model: str = "", firmware: str = "", samples: Optional[List[dict]] = None) -> int:
        now = time.time()
        with self._lock, self._db:
            self._db.execute(
                "INSERT INTO units (serial, model, firmware, first_seen) VALUES (?, ?, ?, ?) "
                "ON CONFLICT(serial) DO UPDATE SET firmware = excluded.firmware, "
                "model = CASE WHEN excluded.model != '' THEN excluded.model ELSE units.model END",
                (serial, model, firmware, now))
            cur = self._db.execute(
                "INSERT INTO results (serial, kind, station, passed, metrics, samples, created) VALUES (?,?,?,?,?,?,?)",
                (serial, kind, station, int(passed), json.dumps(metrics), json.dumps(samples or []), now))
            return cur.lastrowid

    def _result(self, row: sqlite3.Row, with_samples: bool = False) -> dict:
        out = {k: row[k] for k in ("id", "serial", "kind", "station", "created")}
        out.update(passed=bool(row["passed"]), metrics=json.loads(row["metrics"]))
        if with_samples:
            out["samples"] = json.loads(row["samples"])
        return out

    def unit(self, serial: str) -> Optional[dict]:
        with self._lock:
            unit = self._db.execute("SELECT * FROM units WHERE serial = ?", (serial,)).fetchone()
            if unit is None:
                return None
            rows = self._db.execute("SELECT * FROM results WHERE serial = ? ORDER BY id", (serial,)).fetchall()
        return {**dict(unit), "results": [self._result(r, with_samples=True) for r in rows]}

    def results(self, kind: Optional[str] = None, passed: Optional[bool] = None, limit: int = 100) -> List[dict]:
        sql, args = "SELECT * FROM results WHERE 1=1", []
        if kind:
            sql, args = sql + " AND kind = ?", args + [kind]
        if passed is not None:
            sql, args = sql + " AND passed = ?", args + [int(passed)]
        with self._lock:
            rows = self._db.execute(sql + " ORDER BY id DESC LIMIT ?", args + [limit]).fetchall()
        return [self._result(r) for r in rows]

    def export_rows(self) -> Iterator[dict]:
        """One flat row per result (metrics as columns): the training/analysis dataset for the AI team."""
        with self._lock:
            rows = self._db.execute(
                "SELECT r.*, u.model, u.firmware FROM results r JOIN units u USING (serial) ORDER BY r.id").fetchall()
        for r in rows:
            yield {"id": r["id"], "serial": r["serial"], "model": r["model"], "firmware": r["firmware"],
                   "kind": r["kind"], "station": r["station"], "passed": r["passed"], "created": r["created"],
                   **json.loads(r["metrics"])}
