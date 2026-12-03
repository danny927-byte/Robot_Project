"""Medication guidance checks (no ROS, no network): number checks, template fallback, the example record."""
import http.client
import json
import os
import sys
import tempfile
import unittest
import urllib.error
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from delivery_mission.core import guidance as G  # noqa: E402

RECORDS = Path(__file__).resolve().parents[4] / "data" / "examples" / "records"


class FakeBackend:
    name = "fake"

    def __init__(self, reply=None, exc=None):
        self.reply, self.exc, self.calls = reply, exc, 0

    def generate(self, rec, timeout_s):
        self.calls += 1
        if self.exc:
            raise self.exc
        return self.reply


class GuidanceTests(unittest.TestCase):
    def setUp(self):
        self.rec = G.load_record(RECORDS, "MOCK-RX-001")

    def test_example_record_and_documents(self):
        self.assertEqual(self.rec.medications[0].times_per_day, 3)
        self.assertEqual(self.rec.medications[0].days, 5)
        self.assertEqual(G.documents_exist(self.rec), [], "run scripts/make_mock_documents.py")
        self.assertEqual(len(self.rec.documents), 2)

    def test_template_passes_its_own_check(self):
        text = G.template_text(self.rec)
        self.assertIn("하루 3번", text)
        self.assertIsNone(G.check_text(text, self.rec))

    def test_good_llm_text_is_used(self):
        text = ("급성 기관지염 치료를 위한 약이에요. 모의항생제A 캡슐 500mg을 1캡슐씩 하루 3번, "
                "식후 30분에 5일 동안 드세요. 나아져도 끝까지 드세요.")
        g = G.make_guidance(self.rec, FakeBackend(text))
        self.assertEqual((g.source, g.text), ("llm", text))

    def test_wrong_number_falls_back(self):
        g = G.make_guidance(self.rec, FakeBackend("1캡슐씩 하루 2번, 식후 30분에 5일 동안 드세요."))
        self.assertEqual(g.source, "template")
        self.assertTrue(g.reason.startswith("unknown_number:2"), g.reason)
        self.assertEqual(g.text, G.template_text(self.rec))
        self.assertIn("하루 2번", g.rejected_text)

    def test_missing_days_falls_back(self):
        g = G.make_guidance(self.rec, FakeBackend("1캡슐씩 하루 3번 식후 30분에 드세요."))
        self.assertEqual((g.source, g.reason), ("template", "missing_number:MOCK-A:5"))

    def test_words_instead_of_numerals_fall_back(self):
        g = G.make_guidance(self.rec, FakeBackend("한 캡슐씩 하루 세 번, 닷새 동안 드세요."))
        self.assertEqual(g.source, "template")

    def test_errors_and_slow_replies_fall_back(self):
        for exc in (urllib.error.URLError("down"), TimeoutError("slow"), ValueError("bad json"), KeyError("text"),
                    TypeError("list indices"), http.client.IncompleteRead(b"{"), AttributeError("strip")):
            with self.subTest(exc=type(exc).__name__):
                g = G.make_guidance(self.rec, FakeBackend(exc=exc))
                self.assertEqual(g.source, "template")
                self.assertTrue(g.reason.startswith("llm_error:"), g.reason)
        ticks = iter([0.0, 20.0])
        good = G.template_text(self.rec)
        g = G.make_guidance(self.rec, FakeBackend(good), timeout_s=15.0, clock=lambda: next(ticks))
        self.assertEqual((g.source, g.reason), ("template", "llm_timeout"))

    def test_no_backend_is_template(self):
        g = G.make_guidance(self.rec, None)
        self.assertEqual((g.source, g.reason), ("template", "llm_disabled"))

    def test_record_must_be_simulation_only(self):
        with tempfile.TemporaryDirectory() as d:
            data = json.loads((RECORDS / "MOCK-RX-001.json").read_text(encoding="utf-8"))
            data["simulation_only"] = False
            (Path(d) / "MOCK-RX-001.json").write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaises(G.RecordError):
                G.load_record(Path(d), "MOCK-RX-001")
        with self.assertRaises(G.RecordError):
            G.load_record(RECORDS, "../etc/passwd")

    def test_prompt_carries_confirmed_values(self):
        prompt = G.build_prompt(self.rec)
        self.assertIn('"times_per_day": 3', prompt)
        self.assertIn("Arabic numerals", prompt)

    def test_gemini_without_key_is_unavailable(self):
        old = os.environ.pop("GEMINI_API_KEY", None)
        try:
            b = G.GeminiBackend(api_key="")
            if not G.KEY_FILE.exists():
                self.assertFalse(b.available)
                g = G.make_guidance(self.rec, b)
                self.assertEqual(g.source, "template")
        finally:
            if old is not None:
                os.environ["GEMINI_API_KEY"] = old


if __name__ == "__main__":
    unittest.main()
