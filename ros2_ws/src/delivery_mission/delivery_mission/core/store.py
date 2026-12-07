"""SQLite delivery store (ROS-independent).

One row per delivery, linked by ``delivery_id`` to the prescription, the
package (bag) and the stored reference appearance. Every state change is
appended to ``delivery_events`` with its time, so failures stay visible.

The runtime DB lives under ``data/runtime/`` (Git-ignored).
"""
from __future__ import annotations

import secrets
import sqlite3
import threading
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, List, Optional, Union

from .payloads import Prescription

TERMINAL_STATES = ("done", "failed", "cancelled")

_SCHEMA = """
CREATE TABLE IF NOT EXISTS deliveries (
    delivery_id      TEXT PRIMARY KEY,
    prescription_id  TEXT NOT NULL,
    package_id       TEXT NOT NULL,
    prescription_json TEXT NOT NULL,
    state            TEXT NOT NULL,
    reason           TEXT NOT NULL DEFAULT '',
    appearance_path  TEXT,
    feature_version  TEXT,
    card_id          TEXT,
    created_at       TEXT NOT NULL,
    updated_at       TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_deliveries_rx ON deliveries(prescription_id);
CREATE TABLE IF NOT EXISTS delivery_events (
    id           INTEGER PRIMARY KEY AUTOINCREMENT,
    delivery_id  TEXT NOT NULL REFERENCES deliveries(delivery_id),
    state        TEXT NOT NULL,
    reason       TEXT NOT NULL DEFAULT '',
    at           TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS meta (key TEXT PRIMARY KEY, value TEXT NOT NULL);
"""
DB_SCHEMA_VERSION = "1"


class DuplicatePrescription(ValueError):
    def __init__(self, prescription_id: str, delivery_id: str, state: str) -> None:
        super().__init__(f"prescription {prescription_id} already used by {delivery_id} ({state})")
        self.prescription_id, self.delivery_id, self.state = prescription_id, delivery_id, state


class UnknownDelivery(KeyError):
    pass


@dataclass(frozen=True)
class Delivery:
    delivery_id: str
    prescription_id: str
    package_id: str
    state: str
    reason: str
    appearance_path: Optional[str]
    feature_version: Optional[str]
    card_id: Optional[str]
    created_at: str
    updated_at: str


@dataclass(frozen=True)
class DeliveryEvent:
    delivery_id: str
    state: str
    reason: str
    at: str


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def new_delivery_id() -> str:
    return "DLV-" + datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S") + "-" + secrets.token_hex(3)


class DeliveryStore:
    """Thread-safe (single connection + lock) SQLite store."""

    def __init__(
        self,
        path: Union[str, Path] = ":memory:",
        clock: Callable[[], str] = utc_now,
        id_factory: Callable[[], str] = new_delivery_id,
    ) -> None:
        if str(path) != ":memory:":
            Path(path).parent.mkdir(parents=True, exist_ok=True)
        self._db = sqlite3.connect(str(path), check_same_thread=False)
        self._db.row_factory = sqlite3.Row
        self._lock = threading.Lock()
        self._clock, self._id_factory = clock, id_factory
        with self._lock, self._db:
            self._db.executescript(_SCHEMA)
            row = self._db.execute("SELECT value FROM meta WHERE key='schema_version'").fetchone()
            if row is None:
                self._db.execute("INSERT INTO meta VALUES ('schema_version', ?)", (DB_SCHEMA_VERSION,))
            elif row[0] != DB_SCHEMA_VERSION:
                raise ValueError(f"unsupported delivery DB schema {row[0]}, expected {DB_SCHEMA_VERSION}")

    def close(self) -> None:
        self._db.close()

    def create(self, prescription: Prescription) -> Delivery:
        """Register a prescription. The same prescription is never delivered twice,
        unless its earlier delivery ended in ``failed`` or ``cancelled``."""
        with self._lock, self._db:
            for row in self._db.execute(
                "SELECT delivery_id, state FROM deliveries WHERE prescription_id=?",
                (prescription.prescription_id,),
            ):
                if row["state"] not in ("failed", "cancelled"):
                    raise DuplicatePrescription(prescription.prescription_id, row["delivery_id"], row["state"])
            now, delivery_id = self._clock(), self._id_factory()
            self._db.execute(
                "INSERT INTO deliveries (delivery_id, prescription_id, package_id, prescription_json, state,"
                " created_at, updated_at) VALUES (?,?,?,?,?,?,?)",
                (delivery_id, prescription.prescription_id, prescription.package_id,
                 prescription.to_payload(), "registered", now, now),
            )
            self._db.execute(
                "INSERT INTO delivery_events (delivery_id, state, reason, at) VALUES (?,?,?,?)",
                (delivery_id, "registered", "", now),
            )
        return self.get(delivery_id)

    def get(self, delivery_id: str) -> Delivery:
        with self._lock:
            row = self._db.execute(
                "SELECT delivery_id, prescription_id, package_id, state, reason, appearance_path,"
                " feature_version, card_id, created_at, updated_at FROM deliveries WHERE delivery_id=?",
                (delivery_id,),
            ).fetchone()
        if row is None:
            raise UnknownDelivery(delivery_id)
        return Delivery(**dict(row))

    def set_state(self, delivery_id: str, state: str, reason: str = "") -> Delivery:
        with self._lock, self._db:
            row = self._db.execute("SELECT state FROM deliveries WHERE delivery_id=?", (delivery_id,)).fetchone()
            if row is None:
                raise UnknownDelivery(delivery_id)
            if row["state"] in TERMINAL_STATES:
                raise ValueError(f"delivery {delivery_id} already {row['state']}")
            now = self._clock()
            self._db.execute("UPDATE deliveries SET state=?, reason=?, updated_at=? WHERE delivery_id=?",
                             (state, reason, now, delivery_id))
            self._db.execute("INSERT INTO delivery_events (delivery_id, state, reason, at) VALUES (?,?,?,?)",
                             (delivery_id, state, reason, now))
        return self.get(delivery_id)

    def set_appearance(self, delivery_id: str, path: str, feature_version: str) -> Delivery:
        with self._lock, self._db:
            cur = self._db.execute(
                "UPDATE deliveries SET appearance_path=?, feature_version=?, updated_at=? WHERE delivery_id=?",
                (path, feature_version, self._clock(), delivery_id),
            )
            if cur.rowcount == 0:
                raise UnknownDelivery(delivery_id)
        return self.get(delivery_id)

    def purge_appearance(self, delivery_id: str) -> Delivery:
        """After the delivery ends: forget the stored appearance (the reference files are deleted by the
        caller). Keeps the delivery row and adds an ``appearance_purged`` event."""
        with self._lock, self._db:
            now = self._clock()
            cur = self._db.execute(
                "UPDATE deliveries SET appearance_path=NULL, updated_at=? WHERE delivery_id=?", (now, delivery_id))
            if cur.rowcount == 0:
                raise UnknownDelivery(delivery_id)
            self._db.execute("INSERT INTO delivery_events (delivery_id, state, reason, at) VALUES (?,?,?,?)",
                             (delivery_id, "appearance_purged", "", now))
        return self.get(delivery_id)

    def events(self, delivery_id: str) -> List[DeliveryEvent]:
        with self._lock:
            rows = self._db.execute(
                "SELECT delivery_id, state, reason, at FROM delivery_events WHERE delivery_id=? ORDER BY id",
                (delivery_id,),
            ).fetchall()
        return [DeliveryEvent(**dict(r)) for r in rows]
