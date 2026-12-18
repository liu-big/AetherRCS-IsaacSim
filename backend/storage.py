"""SQLite persistence layer for completed tasks, KPI telemetry history,
system events, and user-saved custom maps.
"""

from __future__ import annotations

import json
import sqlite3
import time
from pathlib import Path
from typing import Any, Dict, List, Optional


class Storage:
    def __init__(self, db_path: str) -> None:
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self.conn = sqlite3.connect(str(self.db_path), check_same_thread=False)
        self.conn.row_factory = sqlite3.Row
        self._init_schema()

    def _init_schema(self) -> None:
        cur = self.conn.cursor()
        cur.executescript(
            """
            CREATE TABLE IF NOT EXISTS completed_tasks (
                task_id TEXT PRIMARY KEY,
                source_system TEXT,
                pickup_label TEXT,
                dropoff_label TEXT,
                priority INTEGER,
                assigned_agv TEXT,
                cargo_sku TEXT,
                cargo_weight INTEGER,
                created_at REAL,
                completed_at REAL,
                cycle_time_sec REAL
            );
            CREATE TABLE IF NOT EXISTS kpi_snapshots (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                timestamp REAL,
                map_id TEXT,
                algorithm TEXT,
                active_agvs INTEGER,
                utilization_pct REAL,
                throughput_per_hr REAL,
                pending_tasks INTEGER,
                avg_wait_sec REAL,
                deadlocks_resolved INTEGER
            );
            CREATE TABLE IF NOT EXISTS custom_maps (
                map_id TEXT PRIMARY KEY,
                name TEXT,
                description TEXT,
                updated_at REAL,
                payload_json TEXT
            );
            """
        )
        self.conn.commit()

    def record_completed_task(self, task_dict: Dict[str, Any]) -> None:
        cargo = task_dict.get("cargo") or {}
        created = float(task_dict.get("created_at") or time.time())
        completed = float(task_dict.get("completed_at") or time.time())
        cur = self.conn.cursor()
        cur.execute(
            """
            INSERT OR REPLACE INTO completed_tasks
            (task_id, source_system, pickup_label, dropoff_label, priority,
             assigned_agv, cargo_sku, cargo_weight, created_at, completed_at, cycle_time_sec)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                task_dict["task_id"],
                task_dict.get("source_system", "WMS"),
                task_dict.get("pickup_label", ""),
                task_dict.get("dropoff_label", ""),
                int(task_dict.get("priority", 2)),
                task_dict.get("assigned_agv", ""),
                cargo.get("sku", ""),
                int(cargo.get("weight_kg", 0)),
                created,
                completed,
                round(max(0.1, completed - created), 2),
            ),
        )
        self.conn.commit()

    def record_kpi(self, snap: Dict[str, Any]) -> None:
        cur = self.conn.cursor()
        cur.execute(
            """
            INSERT INTO kpi_snapshots
            (timestamp, map_id, algorithm, active_agvs, utilization_pct,
             throughput_per_hr, pending_tasks, avg_wait_sec, deadlocks_resolved)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
            """,
            (
                time.time(),
                snap.get("map_id", ""),
                snap.get("algorithm", ""),
                int(snap.get("active_agvs", 0)),
                float(snap.get("utilization_pct", 0.0)),
                float(snap.get("throughput_per_hr", 0.0)),
                int(snap.get("pending_tasks", 0)),
                float(snap.get("avg_wait_sec", 0.0)),
                int(snap.get("deadlocks_resolved", 0)),
            ),
        )
        # Keep only the most recent 600 snapshots
        cur.execute(
            "DELETE FROM kpi_snapshots WHERE id NOT IN (SELECT id FROM kpi_snapshots ORDER BY id DESC LIMIT 600)"
        )
        self.conn.commit()

    def get_recent_tasks(self, limit: int = 50) -> List[Dict[str, Any]]:
        cur = self.conn.cursor()
        rows = cur.execute(
            "SELECT * FROM completed_tasks ORDER BY completed_at DESC LIMIT ?",
            (limit,),
        ).fetchall()
        return [dict(r) for r in rows]

    def save_custom_map(self, map_dict: Dict[str, Any]) -> None:
        cur = self.conn.cursor()
        cur.execute(
            """
            INSERT OR REPLACE INTO custom_maps (map_id, name, description, updated_at, payload_json)
            VALUES (?, ?, ?, ?, ?)
            """,
            (
                map_dict["map_id"],
                map_dict.get("name", "自定义地图"),
                map_dict.get("description", ""),
                time.time(),
                json.dumps(map_dict, ensure_ascii=False),
            ),
        )
        self.conn.commit()

    def load_custom_map(self, map_id: str) -> Optional[Dict[str, Any]]:
        cur = self.conn.cursor()
        row = cur.execute(
            "SELECT payload_json FROM custom_maps WHERE map_id = ?", (map_id,)
        ).fetchone()
        if not row:
            return None
        return json.loads(row["payload_json"])

    def list_custom_maps(self) -> List[Dict[str, Any]]:
        cur = self.conn.cursor()
        rows = cur.execute(
            "SELECT map_id, name, description, updated_at FROM custom_maps ORDER BY updated_at DESC"
        ).fetchall()
        return [dict(r) for r in rows]

    def close(self) -> None:
        self.conn.close()
