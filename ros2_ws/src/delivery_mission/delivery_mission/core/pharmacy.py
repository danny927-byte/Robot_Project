"""Virtual pharmacy (ROS-independent).

Preparation is modelled as a timer on the caller's clock (use ROS sim time
in the node). The bag QR read at the counter must match the delivery's
package and prescription before the bag is "loaded".
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

from .payloads import BagLabel, PayloadError, Prescription, parse_bag

PREPARING = "preparing"
READY = "ready"
LOADED = "loaded"
CANCELLED = "cancelled"
UNKNOWN = "unknown"


@dataclass
class _Order:
    delivery_id: str
    prescription: Prescription
    requested_at: float
    ready_at: float
    status: str = PREPARING


@dataclass(frozen=True)
class BagCheck:
    ok: bool
    reason: str  # ok, unknown_delivery, not_ready, unreadable:<payload reason>, package_mismatch, prescription_mismatch, cancelled, already_loaded


class VirtualPharmacy:
    def __init__(self, prep_time_s: float = 20.0) -> None:
        if prep_time_s < 0:
            raise ValueError("prep_time_s must be >= 0")
        self.prep_time_s = prep_time_s
        self._orders: Dict[str, _Order] = {}

    def request(self, delivery_id: str, prescription: Prescription, now_s: float) -> bool:
        """Accept a preparation request. Re-requesting the same delivery is idempotent;
        a second active order for the same prescription is refused."""
        existing = self._orders.get(delivery_id)
        if existing is not None:
            return existing.status != CANCELLED and existing.prescription == prescription
        for order in self._orders.values():
            if order.prescription.prescription_id == prescription.prescription_id and order.status != CANCELLED:
                return False
        self._orders[delivery_id] = _Order(delivery_id, prescription, now_s, now_s + self.prep_time_s)
        return True

    def status(self, delivery_id: str, now_s: float) -> str:
        order = self._orders.get(delivery_id)
        if order is None:
            return UNKNOWN
        if order.status == PREPARING and now_s >= order.ready_at:
            order.status = READY
        return order.status

    def cancel(self, delivery_id: str) -> bool:
        order = self._orders.get(delivery_id)
        if order is None or order.status == LOADED:
            return False
        order.status = CANCELLED
        return True

    def verify_and_load(self, delivery_id: str, scanned_payload: str, now_s: float) -> BagCheck:
        status = self.status(delivery_id, now_s)
        if status == UNKNOWN:
            return BagCheck(False, "unknown_delivery")
        if status == CANCELLED:
            return BagCheck(False, "cancelled")
        if status == LOADED:
            return BagCheck(False, "already_loaded")
        if status != READY:
            return BagCheck(False, "not_ready")
        try:
            label: BagLabel = parse_bag(scanned_payload)
        except PayloadError as exc:
            return BagCheck(False, f"unreadable:{exc.reason}")
        order = self._orders[delivery_id]
        if label.package_id != order.prescription.package_id:
            return BagCheck(False, "package_mismatch")
        if label.prescription_id != order.prescription.prescription_id:
            return BagCheck(False, "prescription_mismatch")
        order.status = LOADED
        return BagCheck(True, "ok")
