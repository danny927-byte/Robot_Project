"""Unit tests for delivery_mission.core (no ROS). Synthetic data only."""
import json
import os
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from delivery_mission.core import (  # noqa: E402
    BagLabel, DeliveryStore, DuplicatePrescription, PayloadError, VirtualPharmacy,
    parse_bag, parse_prescription, payload_kind,
)
from delivery_mission.core import mission as M  # noqa: E402
from delivery_mission.core.qr import decode_qr, encode_qr  # noqa: E402

EXAMPLE = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "data", "examples", "prescription.json")
RX_TEXT = json.dumps({
    "prescription_id": "MOCK-RX-001", "package_id": "MOCK-PK-001",
    "medications": [{"code": "MOCK-A", "quantity": 1}], "simulation_only": True,
})
BAG_OK = BagLabel("MOCK-PK-001", "MOCK-RX-001").to_payload()


class PayloadTests(unittest.TestCase):
    def test_repo_example_parses(self):
        with open(EXAMPLE, encoding="utf-8") as f:
            rx = parse_prescription(f.read())
        self.assertEqual((rx.prescription_id, rx.package_id), ("MOCK-RX-001", "MOCK-PK-001"))
        self.assertEqual(rx.medications[0].quantity, 1)

    def test_roundtrip_and_kind(self):
        rx = parse_prescription(RX_TEXT)
        self.assertEqual(parse_prescription(rx.to_payload()), rx)
        self.assertEqual(payload_kind(rx.to_payload()), "prescription")
        self.assertEqual(payload_kind(BAG_OK), "bag")
        self.assertEqual(parse_bag(BAG_OK).package_id, "MOCK-PK-001")

    def test_rejections(self):
        cases = {
            "": "empty",
            "hello": "not_json",
            "[1]": "not_object",
            json.dumps({**json.loads(RX_TEXT), "simulation_only": False}): "not_simulation_data",
            json.dumps({k: v for k, v in json.loads(RX_TEXT).items() if k != "simulation_only"}): "not_simulation_data",
            json.dumps({**json.loads(RX_TEXT), "medications": []}): "no_medications",
            json.dumps({**json.loads(RX_TEXT), "medications": [{"code": "A", "quantity": 0}]}): "bad_quantity",
            json.dumps({**json.loads(RX_TEXT), "medications": [{"code": "A", "quantity": True}]}): "bad_quantity",
            json.dumps({**json.loads(RX_TEXT), "prescription_id": "../etc"}): "bad_id",
            BAG_OK: "wrong_kind",
            "x" * 3000: "too_long",
        }
        for text, reason in cases.items():
            with self.subTest(reason=reason):
                with self.assertRaises(PayloadError) as ctx:
                    parse_prescription(text)
                self.assertEqual(ctx.exception.reason, reason)
        with self.assertRaises(PayloadError):
            parse_bag(RX_TEXT)  # a prescription is not a bag


class QrTests(unittest.TestCase):
    def test_encode_decode_roundtrip(self):
        for text in (RX_TEXT, BAG_OK):
            img = encode_qr(text, module_px=6)
            self.assertEqual(img.dtype, np.uint8)
            self.assertEqual(decode_qr(img), [text])

    def test_decode_in_cluttered_colour_frame(self):
        frame = np.full((480, 640, 3), (60, 120, 30), np.uint8)
        qr = cv2.cvtColor(encode_qr(BAG_OK, module_px=4), cv2.COLOR_GRAY2BGR)
        h, w = qr.shape[:2]
        frame[100:100 + h, 200:200 + w] = qr
        cv2.rectangle(frame, (10, 10), (120, 300), (0, 0, 255), -1)
        self.assertEqual(decode_qr(frame), [BAG_OK])

    def test_crop_fallback_when_full_frame_decode_fails(self):
        # Server lobby frame (TurtleBot 4): detect() finds the code, full-frame decode returns nothing.
        from unittest import mock
        from delivery_mission.core import qr as Q
        frame = np.full((600, 800), 190, np.uint8)
        code = encode_qr(RX_TEXT, module_px=4)
        h, w = code.shape
        frame[60:60 + h, 450:450 + w] = code
        real = Q._decode_gray

        def full_frame_fails(gray):
            return [] if gray.shape[0] >= 600 else real(gray)
        with mock.patch.object(Q, "_decode_gray", side_effect=full_frame_fails):
            self.assertEqual(decode_qr(frame), [RX_TEXT])

    def test_aliased_low_resolution_code(self):
        # ~3.2 px/module, slight keystone, nearest-neighbour sampling: the aliasing seen when the
        # TurtleBot 4 camera tilt changes (docs/08). OpenCV 4.6 QRCodeDetector alone reads none of these.
        with open(EXAMPLE, encoding="utf-8") as f:
            rx = parse_prescription(f.read()).to_payload()
        code = encode_qr(rx, module_px=12)
        side = 3.2 * code.shape[0] / 12
        src = np.float32([[0, 0], [code.shape[1], 0], [code.shape[1], code.shape[0]], [0, code.shape[0]]])
        k = 0.06
        for x0 in (300.37, 305.37, 310.37):
            dst = np.float32([[x0, 200.21 - k * side / 2], [x0 + side, 200.21 + k * side / 2],
                              [x0 + side, 200.21 + side * (1 - k / 2)], [x0, 200.21 + side * (1 + k / 2)]])
            frame = cv2.warpPerspective(code, cv2.getPerspectiveTransform(src, dst), (800, 600),
                                        flags=cv2.INTER_NEAREST, borderValue=170)
            self.assertEqual(decode_qr(frame), [rx], x0)

    def test_no_qr_and_bad_input(self):
        self.assertEqual(decode_qr(np.zeros((100, 100, 3), np.uint8)), [])
        self.assertEqual(decode_qr(np.zeros((0, 0), np.uint8)), [])
        self.assertEqual(decode_qr(None), [])


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.ids = iter(f"DLV-{i}" for i in range(100))
        self.store = DeliveryStore(":memory:", clock=lambda: "t", id_factory=lambda: next(self.ids))
        self.rx = parse_prescription(RX_TEXT)

    def tearDown(self):
        self.store.close()

    def test_purge_appearance_after_terminal(self):
        d = self.store.create(self.rx)
        self.store.set_appearance(d.delivery_id, "ref/DLV-0/appearance.json", "hsv-hist/abc")
        self.store.set_state(d.delivery_id, "done", "virtual_handover")
        got = self.store.purge_appearance(d.delivery_id)
        self.assertIsNone(got.appearance_path)
        self.assertEqual((got.state, got.feature_version), ("done", "hsv-hist/abc"))
        self.assertEqual([e.state for e in self.store.events(d.delivery_id)][-1], "appearance_purged")

    def test_create_and_events(self):
        d = self.store.create(self.rx)
        self.assertEqual((d.delivery_id, d.state, d.package_id), ("DLV-0", "registered", "MOCK-PK-001"))
        self.store.set_appearance(d.delivery_id, "data/runtime/reference/DLV-0/appearance.json", "hsv-hist/abc")
        self.store.set_state(d.delivery_id, "to_pharmacy")
        self.store.set_state(d.delivery_id, "failed", "bag_mismatch:package_mismatch")
        got = self.store.get(d.delivery_id)
        self.assertEqual((got.state, got.reason, got.feature_version), ("failed", "bag_mismatch:package_mismatch", "hsv-hist/abc"))
        self.assertEqual([e.state for e in self.store.events(d.delivery_id)], ["registered", "to_pharmacy", "failed"])
        with self.assertRaises(ValueError):
            self.store.set_state(d.delivery_id, "done")  # terminal is final

    def test_duplicate_prescription(self):
        d = self.store.create(self.rx)
        with self.assertRaises(DuplicatePrescription):
            self.store.create(self.rx)
        self.store.set_state(d.delivery_id, "cancelled")
        self.assertEqual(self.store.create(self.rx).delivery_id, "DLV-1")  # allowed after cancel

    def test_persists_on_disk(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "runtime", "deliveries.db")
            s = DeliveryStore(path, id_factory=lambda: "DLV-X")
            s.create(self.rx)
            s.close()
            s = DeliveryStore(path)
            self.assertEqual(s.get("DLV-X").prescription_id, "MOCK-RX-001")
            s.close()


class PharmacyTests(unittest.TestCase):
    def setUp(self):
        self.p = VirtualPharmacy(prep_time_s=10)
        self.rx = parse_prescription(RX_TEXT)

    def test_prepare_verify_load(self):
        self.assertTrue(self.p.request("D1", self.rx, now_s=0))
        self.assertTrue(self.p.request("D1", self.rx, now_s=1))  # idempotent
        self.assertFalse(self.p.request("D2", self.rx, now_s=1))  # same prescription twice
        self.assertEqual(self.p.verify_and_load("D1", BAG_OK, now_s=5).reason, "not_ready")
        self.assertEqual(self.p.status("D1", now_s=10), "ready")
        self.assertEqual(self.p.verify_and_load("D1", "garbage", 11).reason, "unreadable:not_json")
        self.assertEqual(self.p.verify_and_load("D1", RX_TEXT, 11).reason, "unreadable:wrong_kind")
        self.assertTrue(self.p.verify_and_load("D1", BAG_OK, 11).ok)
        self.assertEqual(self.p.verify_and_load("D1", BAG_OK, 12).reason, "already_loaded")

    def test_mismatch_and_cancel(self):
        self.p.request("D1", self.rx, 0)
        wrong_pkg = BagLabel("MOCK-PK-999", "MOCK-RX-001").to_payload()
        wrong_rx = BagLabel("MOCK-PK-001", "MOCK-RX-999").to_payload()
        self.assertEqual(self.p.verify_and_load("D1", wrong_pkg, 20).reason, "package_mismatch")
        self.assertEqual(self.p.verify_and_load("D1", wrong_rx, 20).reason, "prescription_mismatch")
        self.assertEqual(self.p.verify_and_load("D9", BAG_OK, 20).reason, "unknown_delivery")
        self.assertTrue(self.p.cancel("D1"))
        self.assertEqual(self.p.verify_and_load("D1", BAG_OK, 20).reason, "cancelled")


def kinds(cmds):
    return [type(c).__name__ for c in cmds if not isinstance(c, M.Persist)]


def nav(cmds):
    return next(c for c in cmds if isinstance(c, M.Navigate))


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.m = M.DeliveryMission(M.MissionConfig(observation_points=("o1", "o2"), search_rounds=1,
                                                   observations_per_point=2, prep_timeout_s=30))

    def test_register_delay_step_back(self):
        m = M.DeliveryMission(M.MissionConfig(observation_points=("o1",), register_delay_s=6.0))
        m.start()
        cmds = m.on_prescription("D1")
        reg = [c for c in cmds if type(c).__name__ == "RegisterAppearance"][0]
        persist = [c for c in cmds if type(c).__name__ == "Persist"][0]
        self.assertEqual(reg.delay_s, 6.0)
        self.assertEqual((persist.state, persist.reason), ("register_appearance", "step_back"))

    def _to_waiting_room(self):
        m = self.m
        self.assertEqual(kinds(m.start()), ["ScanPrescription"])
        self.assertEqual(kinds(m.on_prescription("D1")), ["RegisterAppearance"])
        cmds = m.on_appearance(True)
        self.assertEqual(kinds(cmds), ["Navigate", "RequestPreparation"])
        self.assertEqual(nav(cmds).place, "pharmacy")
        self.assertEqual(kinds(m.on_nav_result(nav(cmds).tag, True)), ["CheckPreparation"])
        self.assertEqual(kinds(m.on_preparation_status("preparing", 0)), ["CheckPreparation"])
        self.assertEqual(kinds(m.on_preparation_status("ready", 5)), ["ScanBag"])
        cmds = m.on_bag(True)
        self.assertEqual(nav(cmds).place, "waiting_room")
        cmds = m.on_nav_result(nav(cmds).tag, True)
        self.assertEqual((m.state, nav(cmds).place), (M.SEARCH_MOVE, "o1"))
        return cmds

    def test_unreachable_pharmacy_leaves_return_home_as_last_goal(self):
        # Like MissionNode._run: commands run in order, and a missing service answers synchronously.
        m = self.m
        m.start()
        m.on_prescription("D1")
        sent = []

        def run(cmds):
            for c in cmds:
                if isinstance(c, M.Navigate):
                    sent.append(c.place)
                elif isinstance(c, M.RequestPreparation):
                    run(m.on_preparation_accepted(False, "service_unavailable:/pharmacy/request_preparation"))
        run(m.on_appearance(True))
        self.assertEqual(m.state, M.FAILED)
        self.assertEqual(sent, ["pharmacy", "home"])

    def test_happy_path(self):
        m = self.m
        cmds = self._to_waiting_room()
        self.assertEqual(kinds(m.on_nav_result(nav(cmds).tag, True)), ["FindTarget"])
        cmds = m.on_find_result(M.MATCH, observation=(3.0, 1.0))
        self.assertEqual(kinds(cmds), ["PlanApproach"])
        self.assertEqual(cmds[-1].standoff, m.config.verify_standoff)      # verify from far first
        cmds = m.on_approach_plan(goal=(2.0, 1.0, 0.0))
        self.assertEqual((m.state, nav(cmds).purpose), (M.APPROACHING, "approach_verify"))
        self.assertEqual(kinds(m.on_nav_result(nav(cmds).tag, True)), ["FindTarget"])
        self.assertEqual(m.state, M.VERIFY_TARGET)
        cmds = m.on_find_result(M.MATCH, observation=(3.0, 1.0))
        self.assertEqual(kinds(cmds), ["PlanApproach"])
        self.assertEqual(cmds[-1].standoff, m.config.handover_standoff)    # then close in
        cmds = m.on_approach_plan(goal=(2.5, 1.0, 0.0))
        self.assertEqual((m.state, nav(cmds).purpose), (M.APPROACHING, "approach_handover"))
        self.assertEqual(kinds(m.on_nav_result(nav(cmds).tag, True)), ["Handover"])
        cmds = m.on_handover(True)
        self.assertEqual((m.state, nav(cmds).place), (M.DONE, M.MissionConfig().home_place))
        self.assertIn(M.VERIFY_TARGET, m.history)

    def test_verify_match_without_position_does_not_close_in(self):
        m = self.m
        cmds = self._to_waiting_room()
        m.on_nav_result(nav(cmds).tag, True)
        m.on_find_result(M.MATCH, observation=(3.0, 1.0))
        cmds = m.on_approach_plan(goal=(2.0, 1.0, 0.0))
        m.on_nav_result(nav(cmds).tag, True)
        cmds = m.on_find_result(M.MATCH, observation=None)
        self.assertNotIn("PlanApproach", kinds(cmds))
        self.assertEqual(m.state, M.SEARCH_MOVE)                        # re-search, no handover
        self.assertIn("after=verify_failed:no_position", m.reason)

    def test_no_position_detail_reaches_status(self):
        m = self.m
        cmds = self._to_waiting_room()
        m.on_nav_result(nav(cmds).tag, True)
        m.on_find_result(M.MATCH, observation=(3.0, 1.0))
        cmds = m.on_approach_plan(goal=(2.0, 1.0, 0.0))
        m.on_nav_result(nav(cmds).tag, True)
        m.on_find_result(M.MATCH, observation=None, reason="no_position:too_few_samples")
        self.assertEqual(m.state, M.SEARCH_MOVE)
        self.assertIn("after=verify_failed:no_position:too_few_samples", m.reason)

    def test_standoff_config_validated(self):
        with self.assertRaises(ValueError):
            M.MissionConfig(verify_standoff=1.0, handover_standoff=2.0).validate()

    def test_hold_moves_to_next_point_then_fails(self):
        m = self.m
        cmds = self._to_waiting_room()
        m.on_nav_result(nav(cmds).tag, True)
        self.assertEqual(kinds(m.on_find_result(M.HOLD, reason="ambiguous")), ["FindTarget"])  # retry same point
        cmds = m.on_find_result(M.HOLD, reason="ambiguous")
        self.assertEqual(nav(cmds).place, "o2")
        m.on_nav_result(nav(cmds).tag, True)
        # MATCH without a valid position (depth invalid) must not approach.
        self.assertEqual(kinds(m.on_find_result(M.MATCH, observation=None)), ["FindTarget"])
        cmds = m.on_find_result(M.HOLD)
        self.assertEqual(m.state, M.FAILED)
        self.assertTrue(m.reason.startswith("target_not_found"))
        self.assertEqual(nav(cmds).purpose, "return_home")

    def test_stale_nav_result_ignored(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        cmds = m.on_appearance(True)
        tag = nav(cmds).tag
        self.assertEqual(m.on_nav_result(tag - 1, True), [])
        self.assertEqual(m.state, M.TO_PHARMACY)

    def test_late_success_after_navigation_retry(self):
        m = self.m
        m.start()
        m.on_prescription("D1")
        original = nav(m.on_appearance(True))
        retry = nav(m.on_nav_result(original.tag, False, "timeout"))
        self.assertNotEqual(original.tag, retry.tag)
        self.assertEqual(m.on_nav_result(original.tag, True), [])
        self.assertEqual(m.state, M.TO_PHARMACY)
        self.assertEqual(kinds(m.on_nav_result(retry.tag, True)), ["CheckPreparation"])

    def test_cancel_while_waiting_ignores_late_ready(self):
        m = self.m
        m.start()
        m.on_prescription("D1")
        m.on_nav_result(nav(m.on_appearance(True)).tag, True)
        m.on_preparation_status("preparing", 100)
        cmds = m.cancel()
        self.assertIn(M.CancelPreparation("D1"), cmds)
        self.assertEqual(nav(cmds).purpose, "return_home")
        self.assertEqual(m.on_preparation_status("ready", 101), [])
        self.assertEqual(m.state, M.CANCELLED)

    def test_nav_retry_then_fail(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        cmds = m.on_appearance(True)
        retry = m.on_nav_result(nav(cmds).tag, False, "aborted")
        self.assertEqual(nav(retry).place, "pharmacy")
        cmds = m.on_nav_result(nav(retry).tag, False, "aborted")
        self.assertEqual(m.state, M.FAILED)
        self.assertIn("CancelPreparation", kinds(cmds))

    def test_nav_retry_waits_before_resending(self):
        # An immediate resend hit the same busy controller_server and failed in 50 ms (docs/08 2026-11-24).
        m = self.m
        m.start(); m.on_prescription("D1")
        first = nav(m.on_appearance(True))
        self.assertEqual(first.delay_s, 0.0)
        retry = nav(m.on_nav_result(first.tag, False, "status=6"))
        self.assertEqual(retry.delay_s, m.config.nav_retry_delay_s)
        self.assertGreater(retry.delay_s, 0.0)
        with self.assertRaises(ValueError):
            M.MissionConfig(nav_retry_delay_s=-1.0).validate()

    def test_bag_mismatch_fails_without_retry(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        m.on_nav_result(nav(m.on_appearance(True)).tag, True)
        m.on_preparation_status("ready", 0)
        self.assertEqual(kinds(m.on_bag(False, "unreadable:no_qr")), ["ScanBag"])
        m.on_bag(False, "package_mismatch")
        self.assertEqual((m.state, m.reason), (M.FAILED, "bag_mismatch:package_mismatch"))

    def test_unreadable_qr_retries_wait_for_a_new_frame(self):
        # Retries used to read the same frame within 0.2 s (docs/08 2026-11-23).
        m = M.DeliveryMission(M.MissionConfig(max_scan_attempts=3, scan_retry_s=1.5))
        cmds = m.start()
        self.assertEqual(cmds[-1].delay_s, 0.0)                       # first read: no wait
        retry = m.on_prescription(None, "no_qr")
        self.assertEqual((kinds(retry), retry[0].delay_s), (["ScanPrescription"], 1.5))
        m.on_prescription("D1")
        m.on_nav_result(nav(m.on_appearance(True)).tag, True)
        first = m.on_preparation_status("ready", 0)
        self.assertEqual((kinds(first), first[-1].delay_s), (["ScanBag"], 0.0))
        retry = m.on_bag(False, "unreadable:no_qr")
        self.assertEqual((kinds(retry), retry[0].delay_s), (["ScanBag"], 1.5))
        m.on_bag(False, "unreadable:no_qr")
        m.on_bag(False, "unreadable:no_qr")
        self.assertEqual((m.state, m.reason), (M.FAILED, "bag_unreadable:unreadable:no_qr"))
        with self.assertRaises(ValueError):
            M.MissionConfig(scan_retry_s=-1.0).validate()

    def test_preparation_timeout(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        m.on_nav_result(nav(m.on_appearance(True)).tag, True)
        m.on_preparation_status("preparing", 100)
        m.on_preparation_status("preparing", 129)
        self.assertEqual(m.state, M.WAIT_READY)
        m.on_preparation_status("preparing", 130)
        self.assertEqual((m.state, m.reason), (M.FAILED, "preparation_timeout"))

    def test_duplicate_and_unreadable_prescription(self):
        m = M.DeliveryMission()
        m.start()
        m.on_prescription(None, "duplicate:DLV-0")
        self.assertEqual(m.state, M.FAILED)
        m = M.DeliveryMission(M.MissionConfig(max_scan_attempts=2))
        m.start()
        self.assertEqual(kinds(m.on_prescription(None, "no_qr")), ["ScanPrescription"])
        m.on_prescription(None, "no_qr")
        self.assertEqual((m.state, m.reason), (M.FAILED, "prescription_unreadable:no_qr"))

    def test_camera_not_ready_waits_instead_of_failing(self):
        m = M.DeliveryMission(M.MissionConfig(max_scan_attempts=2, sensor_retry_s=1.0, sensor_wait_s=3.0))
        m.start()
        for _ in range(3):                                   # no_image right after launch: wait, no attempt used
            cmds = m.on_prescription(None, "no_image")
            self.assertEqual(kinds(cmds), ["ScanPrescription"])
            self.assertEqual(cmds[0].delay_s, 1.0)
        self.assertEqual(m.state, M.SCAN_PRESCRIPTION)
        self.assertEqual(kinds(m.on_prescription("D1")), ["RegisterAppearance"])
        cmds = m.on_appearance(False, "stale_image:2.10s")    # fresh wait budget per step
        self.assertEqual((kinds(cmds), cmds[0].delay_s), (["RegisterAppearance"], 1.0))
        self.assertEqual(m.state, M.REGISTER_APPEARANCE)

    def test_partial_body_registration_observes_again(self):
        m = M.DeliveryMission(M.MissionConfig(max_register_attempts=2, sensor_retry_s=1.0, sensor_wait_s=2.0))
        m.start()
        m.on_prescription("D1")
        cmds = m.on_appearance(False, "body_check_unavailable:rgb_depth_not_synchronized")  # depth not ready: wait
        self.assertEqual((kinds(cmds), cmds[0].delay_s), (["RegisterAppearance"], 1.0))
        cmds = m.on_appearance(False, "partial_body:feet=0.85m,height=0.80m")                # upper body only: retry
        self.assertEqual((kinds(cmds), cmds[0].delay_s), (["RegisterAppearance"], 0.0))
        m.on_appearance(False, "partial_body:feet=0.85m,height=0.80m")
        self.assertEqual((m.state, m.reason),
                         (M.FAILED, "appearance_registration_failed:partial_body:feet=0.85m,height=0.80m"))

    def test_camera_wait_is_bounded(self):
        m = M.DeliveryMission(M.MissionConfig(max_scan_attempts=1, sensor_retry_s=1.0, sensor_wait_s=2.0))
        m.start()
        m.on_prescription(None, "service_unavailable:/delivery/scan_qr")
        m.on_prescription(None, "no_image")
        m.on_prescription(None, "no_image")                   # wait budget used up -> normal attempt
        self.assertEqual((m.state, m.reason), (M.FAILED, "prescription_unreadable:no_image"))

    def test_bag_no_image_waits(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        m.on_nav_result(nav(m.on_appearance(True)).tag, True)
        m.on_preparation_status("ready", 0)
        cmds = m.on_bag(False, "unreadable:no_image")
        self.assertEqual((kinds(cmds), cmds[0].delay_s), (["ScanBag"], m.config.sensor_retry_s))
        self.assertEqual(m.state, M.SCAN_BAG)

    def test_lost_target_researches_then_fails(self):
        m = self.m
        cmds = self._to_waiting_room()
        m.on_nav_result(nav(cmds).tag, True)
        m.on_find_result(M.MATCH, observation=(3, 1))
        cmds = m.on_approach_plan((2, 1, 0))
        cmds = m.on_nav_result(nav(cmds).tag, True)       # arrived, verify
        cmds = m.on_find_result(M.HOLD, reason="target_lost")
        self.assertEqual((m.state, nav(cmds).place), (M.SEARCH_MOVE, "o1"))
        m.on_nav_result(nav(cmds).tag, True)
        m.on_find_result(M.MATCH, observation=(3, 1))
        m.on_approach_plan(None, "no_free_standoff")       # second approach failure
        self.assertEqual(m.state, M.FAILED)
        self.assertTrue(m.reason.startswith("approach_failed"))

    def test_cancel(self):
        m = self.m
        m.start(); m.on_prescription("D1")
        m.on_appearance(True)
        cmds = m.cancel()
        self.assertEqual(m.state, M.CANCELLED)
        self.assertEqual(kinds(cmds)[:2], ["CancelNavigation", "CancelPreparation"])
        self.assertEqual(m.cancel(), [])
        self.assertEqual(m.on_bag(True), [])  # events after terminal are ignored


if __name__ == "__main__":
    unittest.main()
