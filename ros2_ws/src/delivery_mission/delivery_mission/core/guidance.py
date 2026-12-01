"""Medication guidance for the handover screen (ROS-independent).

The numbers a patient acts on (dose, times per day, days) come only from the pharmacist-confirmed
record (``data/examples/records/<prescription_id>.json``, standing in for the hospital system).
An LLM may only turn that record plus the (mock) prescription and diagnosis documents into plain
language. Its text is accepted only if every number in it is one the record allows and the dose,
times per day and days of every medication appear; otherwise the fixed template is used. A failed,
slow or missing LLM also falls back to the template, so a delivery never waits on it.

The LLM sits behind :class:`Backend` so another model (e.g. a small on-premise model, so documents
never leave the hospital) can replace :class:`GeminiBackend` without touching the checks.
Only mock documents (``simulation_only``) are ever sent.
"""
from __future__ import annotations

import base64
import json
import os
import re
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Protocol, Sequence, Tuple

GEMINI_API = "https://generativelanguage.googleapis.com/v1beta"
KEY_FILE = Path.home() / ".config/robot_project/gemini_api_key"
MAX_TEXT = 400
_NUM = re.compile(r"\d+(?:\.\d+)?")


class RecordError(ValueError):
    pass


@dataclass(frozen=True)
class Dosing:
    code: str
    name: str
    dose: str            # e.g. "1캡슐"
    times_per_day: int
    timing: str          # e.g. "식후 30분"
    days: int


@dataclass(frozen=True)
class Record:
    prescription_id: str
    medications: Tuple[Dosing, ...]
    cautions: Tuple[str, ...] = ()
    documents: Tuple[Path, ...] = ()   # mock prescription / diagnosis images

    def allowed_numbers(self) -> set:
        nums = set()
        for m in self.medications:
            for text in (m.name, m.dose, m.timing, str(m.times_per_day), str(m.days)):
                nums.update(_NUM.findall(text))
        for c in self.cautions:
            nums.update(_NUM.findall(c))
        return nums


def load_record(records_dir: Path, prescription_id: str) -> Record:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", prescription_id or ""):
        raise RecordError(f"bad prescription_id {prescription_id!r}")
    path = Path(records_dir) / f"{prescription_id}.json"
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise RecordError(f"{path}: {exc}") from exc
    if d.get("simulation_only") is not True or d.get("prescription_id") != prescription_id:
        raise RecordError(f"{path}: not a simulation record for {prescription_id}")
    try:
        meds = tuple(Dosing(str(m["code"]), str(m["name"]), str(m["dose"]), int(m["times_per_day"]),
                            str(m["timing"]), int(m["days"])) for m in d["medications"])
    except (KeyError, TypeError, ValueError) as exc:
        raise RecordError(f"{path}: medication field {exc}") from exc
    if not meds:
        raise RecordError(f"{path}: no medications")
    docs = tuple(Path(records_dir) / name for name in d.get("documents", {}).values())
    return Record(prescription_id, meds, tuple(str(c) for c in d.get("cautions", [])), docs)


def template_text(rec: Record) -> str:
    lines = [f"{m.name}: 1회 {m.dose}, 하루 {m.times_per_day}번 {m.timing}, {m.days}일 동안 드세요."
             for m in rec.medications]
    lines += list(rec.cautions)
    return " ".join(lines)


def check_text(text: str, rec: Record) -> Optional[str]:
    """None if ``text`` is acceptable, else the reason it is rejected."""
    if not text or not text.strip():
        return "empty"
    if len(text) > MAX_TEXT:
        return "too_long"
    nums = _NUM.findall(text)
    extra = sorted(set(nums) - rec.allowed_numbers())
    if extra:
        return "unknown_number:" + ",".join(extra)
    for m in rec.medications:
        for need in [str(m.times_per_day), str(m.days)] + _NUM.findall(m.dose):
            if need not in nums:
                return f"missing_number:{m.code}:{need}"
    return None


class Backend(Protocol):
    name: str

    def generate(self, rec: Record, timeout_s: float) -> str: ...


def build_prompt(rec: Record) -> str:
    fields = [{"name": m.name, "dose": m.dose, "times_per_day": m.times_per_day, "timing": m.timing,
               "days": m.days} for m in rec.medications]
    return (
        "You are a hospital delivery robot handing medicine to a patient (simulation, mock documents). "
        "The attached images are the patient's prescription and diagnosis. Write 2-3 short, friendly "
        "sentences in Korean telling the patient how to take the medicine and, in one clause, why it was "
        "prescribed (from the diagnosis). Use exactly these pharmacist-confirmed values and Arabic numerals "
        "for every number; add no other dose, drug, number or medical advice: "
        + json.dumps({"medications": fields, "cautions": list(rec.cautions)}, ensure_ascii=False)
        + ' Reply with JSON only: {"text": "<guidance>"}'
    )


class GeminiBackend:
    def __init__(self, model: str = "gemini-3-flash-preview", api_key: str = "") -> None:
        self.name = model
        self._key = api_key or os.environ.get("GEMINI_API_KEY") or (
            KEY_FILE.read_text().strip() if KEY_FILE.exists() else "")

    @property
    def available(self) -> bool:
        return bool(self._key)

    def generate(self, rec: Record, timeout_s: float) -> str:
        if not self._key:
            raise RuntimeError("no_api_key")
        parts = [{"text": build_prompt(rec)}]
        for doc in rec.documents:
            mime = "image/png" if doc.suffix.lower() == ".png" else "image/jpeg"
            parts.append({"inline_data": {"mime_type": mime, "data": base64.b64encode(doc.read_bytes()).decode()}})
        body = {"contents": [{"parts": parts}],
                "generationConfig": {"responseMimeType": "application/json", "temperature": 0.2}}
        req = urllib.request.Request(f"{GEMINI_API}/models/{self.name}:generateContent",
                                     data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json", "x-goog-api-key": self._key})
        with urllib.request.urlopen(req, timeout=timeout_s) as r:
            reply = json.loads(r.read())
        text = "".join(p.get("text", "") for p in reply["candidates"][0]["content"]["parts"])
        m = re.search(r"\{.*\}", text, re.S)
        return str(json.loads(m.group(0))["text"]) if m else text


@dataclass
class Guidance:
    text: str
    source: str            # "llm" or "template"
    reason: str = ""       # why the template was used
    latency_s: float = 0.0
    model: str = ""
    rejected_text: str = ""
    extra: dict = field(default_factory=dict)

    def to_json(self, delivery_id: str, prescription_id: str) -> str:
        return json.dumps({"delivery_id": delivery_id, "prescription_id": prescription_id, "text": self.text,
                           "source": self.source, "reason": self.reason, "latency_s": round(self.latency_s, 2),
                           "model": self.model, "rejected_text": self.rejected_text}, ensure_ascii=False)


def make_guidance(rec: Record, backend: Optional[Backend], timeout_s: float = 30.0,
                  clock=time.monotonic) -> Guidance:
    fallback = template_text(rec)
    if backend is None:
        return Guidance(fallback, "template", "llm_disabled")
    t0 = clock()
    try:
        text = backend.generate(rec, timeout_s).strip()
    except (urllib.error.URLError, OSError, ValueError, KeyError, IndexError, TypeError, RuntimeError) as exc:
        return Guidance(fallback, "template", f"llm_error:{type(exc).__name__}:{str(exc)[:80]}",
                        clock() - t0, backend.name)
    latency = clock() - t0
    if latency > timeout_s:
        return Guidance(fallback, "template", "llm_timeout", latency, backend.name, text)
    problem = check_text(text, rec)
    if problem:
        return Guidance(fallback, "template", problem, latency, backend.name, text)
    return Guidance(text, "llm", "", latency, backend.name)


def documents_exist(rec: Record) -> List[Path]:
    """Documents listed in the record that are missing on disk."""
    return [d for d in rec.documents if not d.is_file()]


__all__: Sequence[str] = ("Backend", "Dosing", "GeminiBackend", "Guidance", "Record", "RecordError",
                          "check_text", "load_record", "make_guidance", "template_text")
