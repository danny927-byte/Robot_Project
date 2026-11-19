"""Mock prescription / medicine-bag QR payloads (ROS-independent).

Both QR codes carry compact JSON. Only simulation data is accepted:
``simulation_only`` must be ``true``. No real patient or drug data.

Prescription QR (``data/examples/prescription.json`` is a valid example;
``kind`` defaults to ``"prescription"`` when absent)::

    {"kind": "prescription", "prescription_id": "MOCK-RX-001",
     "package_id": "MOCK-PK-001",
     "medications": [{"code": "MOCK-A", "quantity": 1}],
     "simulation_only": true}

Medicine-bag QR (printed on the bag at the virtual pharmacy)::

    {"kind": "bag", "package_id": "MOCK-PK-001",
     "prescription_id": "MOCK-RX-001", "simulation_only": true}
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Tuple

KIND_PRESCRIPTION = "prescription"
KIND_BAG = "bag"

_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$")
_MAX_PAYLOAD = 2048


class PayloadError(ValueError):
    """The QR text is not a valid mock payload. ``reason`` is machine-readable."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason


@dataclass(frozen=True)
class Medication:
    code: str
    quantity: int


@dataclass(frozen=True)
class Prescription:
    prescription_id: str
    package_id: str
    medications: Tuple[Medication, ...] = field(default_factory=tuple)

    def to_payload(self) -> str:
        return json.dumps({
            "kind": KIND_PRESCRIPTION,
            "prescription_id": self.prescription_id,
            "package_id": self.package_id,
            "medications": [{"code": m.code, "quantity": m.quantity} for m in self.medications],
            "simulation_only": True,
        }, separators=(",", ":"), sort_keys=True)


@dataclass(frozen=True)
class BagLabel:
    package_id: str
    prescription_id: str

    def to_payload(self) -> str:
        return json.dumps({
            "kind": KIND_BAG,
            "package_id": self.package_id,
            "prescription_id": self.prescription_id,
            "simulation_only": True,
        }, separators=(",", ":"), sort_keys=True)


def _load(text: str) -> Dict[str, Any]:
    if not isinstance(text, str) or not text.strip():
        raise PayloadError("empty")
    if len(text) > _MAX_PAYLOAD:
        raise PayloadError("too_long")
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise PayloadError("not_json", str(exc)) from None
    if not isinstance(data, dict):
        raise PayloadError("not_object")
    if data.get("simulation_only") is not True:
        raise PayloadError("not_simulation_data")
    return data


def _id(data: Mapping[str, Any], key: str) -> str:
    value = data.get(key)
    if not isinstance(value, str) or not _ID_RE.match(value):
        raise PayloadError("bad_id", key)
    return value


def payload_kind(text: str) -> str:
    """Return ``"prescription"`` or ``"bag"``; raises ``PayloadError``."""
    kind = _load(text).get("kind", KIND_PRESCRIPTION)
    if kind not in (KIND_PRESCRIPTION, KIND_BAG):
        raise PayloadError("unknown_kind", str(kind))
    return kind


def parse_prescription(text: str) -> Prescription:
    data = _load(text)
    if data.get("kind", KIND_PRESCRIPTION) != KIND_PRESCRIPTION:
        raise PayloadError("wrong_kind", str(data.get("kind")))
    meds_raw = data.get("medications")
    if not isinstance(meds_raw, list) or not meds_raw:
        raise PayloadError("no_medications")
    meds: List[Medication] = []
    for item in meds_raw:
        if not isinstance(item, dict):
            raise PayloadError("bad_medication")
        code = _id(item, "code")
        qty = item.get("quantity")
        if isinstance(qty, bool) or not isinstance(qty, int) or not (1 <= qty <= 100):
            raise PayloadError("bad_quantity", code)
        meds.append(Medication(code, qty))
    return Prescription(_id(data, "prescription_id"), _id(data, "package_id"), tuple(meds))


def parse_bag(text: str) -> BagLabel:
    data = _load(text)
    if data.get("kind") != KIND_BAG:
        raise PayloadError("wrong_kind", str(data.get("kind")))
    return BagLabel(_id(data, "package_id"), _id(data, "prescription_id"))
