"""Delivery mission state machine (ROS-independent).

The machine never talks to ROS. Each event method returns a list of
commands; the ROS node executes them (Nav2 action, services) and feeds the
results back as events. This keeps the whole flow unit-testable.

Flow (docs/06 3.2)::

    scan_prescription -> register_appearance -> to_pharmacy (+ preparation request)
    -> wait_ready -> scan_bag -> to_waiting_room
    -> search_move -> search_observe --MATCH--> plan_approach -> approaching (verify stand-off)
       -> verify_target --MATCH--> plan_approach -> approaching (handover stand-off)
       -> handover -> done (-> return home)
    The target is re-verified from ``verify_standoff`` (far enough for the 1 m camera to see
    the whole person) before the robot closes in to ``handover_standoff``.
    HOLD / lost target -> next observation point; all points exhausted -> failed

Rules carried over from AGENTS.md / docs/06:

* Only one navigation goal is active; every goal has a tag and results of
  stale goals are ignored, so Nav2 and the approach never command together.
* The target is re-found by stored appearance only (``find_target``); no
  tracking ID or simulator ground truth enters this machine.
* An ambiguous / invalid observation never produces an approach goal.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List, Optional, Sequence

from .search import STRATEGIES, SearchPlanner

# ---- states -----------------------------------------------------------------
IDLE = "idle"
SCAN_PRESCRIPTION = "scan_prescription"
REGISTER_APPEARANCE = "register_appearance"
TO_PHARMACY = "to_pharmacy"
WAIT_READY = "wait_ready"
SCAN_BAG = "scan_bag"
TO_WAITING_ROOM = "to_waiting_room"
SEARCH_MOVE = "search_move"
SEARCH_OBSERVE = "search_observe"
PLAN_APPROACH = "plan_approach"
APPROACHING = "approaching"
VERIFY_TARGET = "verify_target"
HANDOVER = "handover"
DONE = "done"
FAILED = "failed"
CANCELLED = "cancelled"
TERMINAL = (DONE, FAILED, CANCELLED)

MATCH = "match"
HOLD = "hold"


# ---- commands (executed by the ROS node) -------------------------------------
@dataclass(frozen=True)
class ScanPrescription:
    delay_s: float = 0.0


@dataclass(frozen=True)
class RegisterAppearance:
    delivery_id: str
    delay_s: float = 0.0


@dataclass(frozen=True)
class RequestPreparation:
    delivery_id: str


@dataclass(frozen=True)
class CheckPreparation:
    delivery_id: str
    delay_s: float = 0.0


@dataclass(frozen=True)
class CancelPreparation:
    delivery_id: str


@dataclass(frozen=True)
class ScanBag:
    delivery_id: str
    delay_s: float = 0.0


@dataclass(frozen=True)
class Navigate:
    tag: int
    place: Optional[str] = None   # named place from the locations config
    pose: Any = None              # or an explicit goal (approach)
    purpose: str = ""
    delay_s: float = 0.0          # wait before sending (retries)


@dataclass(frozen=True)
class CancelNavigation:
    pass


@dataclass(frozen=True)
class FindTarget:
    delivery_id: str
    delay_s: float = 0.0


@dataclass(frozen=True)
class PlanApproach:
    delivery_id: str
    observation: Any
    standoff: float = 0.0          # distance to stop from the person [m]; 0 = planner default


@dataclass(frozen=True)
class Handover:
    delivery_id: str


@dataclass(frozen=True)
class Persist:
    """Record ``state``/``reason`` for ``delivery_id`` in the delivery store."""
    delivery_id: Optional[str]
    state: str
    reason: str = ""


@dataclass
class MissionConfig:
    observation_points: Sequence[str] = ("obs_1", "obs_2", "obs_3")
    search_rounds: int = 2                # passes over all observation points
    observations_per_point: int = 2       # HOLD retries at one point before moving on
    reobserve_delay_s: float = 1.0
    max_nav_retries: int = 1              # per named goal
    # An immediate resend hit the same busy controller_server ("Timed out while waiting for action
    # server to acknowledge goal request for follow_path") and failed again in 50 ms (docs/08 2026-11-24).
    nav_retry_delay_s: float = 2.0
    max_scan_attempts: int = 3            # prescription / bag QR reads
    # Wait between unreadable QR reads so the next read sees a new camera frame: the three bag reads
    # used to run within 0.2 s on the same frame, while the robot was still turning at arrival
    # (docs/08 2026-11-23, MPPI at the pharmacy).
    scan_retry_s: float = 1.0
    max_register_attempts: int = 3
    # Wait after the prescription read before the first appearance registration (demo: the patient held
    # the QR close to the camera and now steps back so the whole body is in view). The state is
    # register_appearance with reason "step_back" during the wait.
    register_delay_s: float = 0.0
    max_approach_attempts: int = 2
    # Camera 1.0 m high, VFOV 46.8 deg: a 1.7 m person is fully visible from ~2.3 m; at 1.0 m only
    # the torso is, and the detector missed it (docs/08 2026-11-22). Verify far, then close in.
    verify_standoff: float = 2.5
    handover_standoff: float = 1.0
    prep_poll_s: float = 2.0
    prep_timeout_s: float = 120.0
    home_place: str = "home"
    # Camera/service not ready yet (no_image, stale_image, service_unavailable) right after launch:
    # wait and retry without using up the read attempts, for at most sensor_wait_s per step.
    sensor_retry_s: float = 1.0
    sensor_wait_s: float = 60.0

    search_strategy: str = "fixed"

    def validate(self) -> None:
        if self.search_strategy not in STRATEGIES:
            raise ValueError(f"unknown search strategy: {self.search_strategy}")
        if not self.observation_points:
            raise ValueError("at least one observation point is required")
        if not (0 < self.handover_standoff <= self.verify_standoff):
            raise ValueError("need 0 < handover_standoff <= verify_standoff")
        for name in ("search_rounds", "observations_per_point", "max_scan_attempts",
                     "max_register_attempts", "max_approach_attempts"):
            if getattr(self, name) < 1:
                raise ValueError(f"{name} must be >= 1")
        if (self.max_nav_retries < 0 or self.nav_retry_delay_s < 0 or self.scan_retry_s < 0
                or self.prep_timeout_s <= 0 or self.prep_poll_s <= 0):
            raise ValueError("bad retry/timeout values")


@dataclass
class _Counters:
    scan: int = 0
    register: int = 0
    bag: int = 0
    nav_retry: int = 0
    approach: int = 0
    at_point: int = 0
    sensor_wait: int = 0     # not-ready retries in the current scan/register step


class DeliveryMission:
    def __init__(self, config: Optional[MissionConfig] = None, *, planner=None, position=None) -> None:
        self.config = config or MissionConfig()
        self.config.validate()
        self.search = planner or SearchPlanner(self.config.observation_points, self.config.search_strategy,
                                               search_rounds=self.config.search_rounds)
        self.position = position or (lambda: (0.0, 0.0))
        self.state = IDLE
        self.reason = ""
        self.delivery_id: Optional[str] = None
        self._tag = 0
        self._nav_place: Optional[str] = None
        self._nav_pose: Any = None
        self._nav_purpose = ""
        self._wait_started: Optional[float] = None
        self._stage = "verify"   # approach stage: verify (far) or handover (close)
        self._c = _Counters()
        self.history: List[str] = [IDLE]

    # ---- helpers --------------------------------------------------------
    @property
    def active_nav_tag(self) -> Optional[int]:
        return self._tag if self.state in (TO_PHARMACY, TO_WAITING_ROOM, SEARCH_MOVE, APPROACHING) else None

    def _go(self, state: str, reason: str = "") -> List[Any]:
        self.state, self.reason = state, reason
        self.history.append(state)
        return [Persist(self.delivery_id, state, reason)]

    def _nav(self, place: Optional[str] = None, pose: Any = None, purpose: str = "") -> Navigate:
        self._tag += 1
        self._nav_place, self._nav_pose, self._nav_purpose = place, pose, purpose
        self._c.nav_retry = 0
        return Navigate(self._tag, place=place, pose=pose, purpose=purpose)

    def _renav(self) -> Navigate:
        self._tag += 1
        return Navigate(self._tag, place=self._nav_place, pose=self._nav_pose, purpose=self._nav_purpose,
                        delay_s=self.config.nav_retry_delay_s)

    def _fail(self, reason: str) -> List[Any]:
        cmds: List[Any] = [CancelNavigation()]
        if self.delivery_id and self.state in (TO_PHARMACY, WAIT_READY, SCAN_BAG):
            cmds.append(CancelPreparation(self.delivery_id))
        cmds += self._go(FAILED, reason)
        cmds.append(self._nav(self.config.home_place, purpose="return_home"))
        return cmds

    def _ignore(self, event: str) -> List[Any]:
        return []

    @staticmethod
    def _not_ready(reason: str) -> bool:
        return any(k in reason for k in ("no_image", "stale_image", "service_unavailable", "body_check_unavailable"))

    def _wait_sensor(self, reason: str) -> bool:
        """True (and count one retry) while the camera/service may still be starting."""
        if not self._not_ready(reason):
            return False
        limit = max(1, int(self.config.sensor_wait_s / max(self.config.sensor_retry_s, 1e-3)))
        if self._c.sensor_wait >= limit:
            return False
        self._c.sensor_wait += 1
        return True

    def _to_point(self, after: str = "") -> List[Any]:
        point = self.search.current
        reason = f"point={point} round={self.search.round}"
        if after:  # why we are searching again (e.g. verify_failed:no_position:too_few_samples)
            reason += f" after={after}"
        cmds = self._go(SEARCH_MOVE, reason)
        self._c.at_point = 0
        cmds.append(self._nav(point, purpose="observe"))
        return cmds

    def _next_point(self, why: str) -> List[Any]:
        if self.search.next_point(self.position()) is None:
            return self._fail(f"target_not_found:{why}")
        return self._to_point()

    # ---- events ---------------------------------------------------------
    def start(self) -> List[Any]:
        if self.state != IDLE:
            return self._ignore("start")
        cmds = self._go(SCAN_PRESCRIPTION)
        cmds.append(ScanPrescription())
        return cmds

    def cancel(self, reason: str = "operator") -> List[Any]:
        if self.state in TERMINAL or self.state == IDLE:
            return self._ignore("cancel")
        cmds: List[Any] = [CancelNavigation()]
        if self.delivery_id and self.state in (TO_PHARMACY, WAIT_READY, SCAN_BAG):
            cmds.append(CancelPreparation(self.delivery_id))
        cmds += self._go(CANCELLED, reason)
        cmds.append(self._nav(self.config.home_place, purpose="return_home"))
        return cmds

    def on_prescription(self, delivery_id: Optional[str], reason: str = "") -> List[Any]:
        """``delivery_id`` set: the node parsed the QR and created the delivery.
        ``None``: no/invalid QR (``reason`` = no_qr, payload error, duplicate:...)."""
        if self.state != SCAN_PRESCRIPTION:
            return self._ignore("prescription")
        if delivery_id is None:
            if reason.startswith("duplicate"):
                return self._go(FAILED, reason)
            if self._wait_sensor(reason):
                return [ScanPrescription(delay_s=self.config.sensor_retry_s)]
            self._c.scan += 1
            if self._c.scan >= self.config.max_scan_attempts:
                return self._go(FAILED, f"prescription_unreadable:{reason}")
            return [ScanPrescription(delay_s=self.config.scan_retry_s)]
        self.delivery_id = delivery_id
        self._c.sensor_wait = 0
        delay = self.config.register_delay_s
        cmds = self._go(REGISTER_APPEARANCE, "step_back" if delay > 0 else "")
        cmds.append(RegisterAppearance(delivery_id, delay_s=delay))
        return cmds

    def on_appearance(self, ok: bool, reason: str = "") -> List[Any]:
        if self.state != REGISTER_APPEARANCE:
            return self._ignore("appearance")
        if not ok:
            if self._wait_sensor(reason):
                return [RegisterAppearance(self.delivery_id, delay_s=self.config.sensor_retry_s)]  # type: ignore[arg-type]
            self._c.register += 1
            if self._c.register >= self.config.max_register_attempts:
                return self._fail(f"appearance_registration_failed:{reason}")
            return [RegisterAppearance(self.delivery_id)]  # type: ignore[arg-type]
        cmds = self._go(TO_PHARMACY)
        # Navigate first: the node runs commands in order and an unreachable pharmacy service answers
        # RequestPreparation at once with a refusal (fail -> return_home). Sent after that, the pharmacy
        # goal would replace return_home and the failed robot would still drive to the pharmacy.
        cmds += [self._nav("pharmacy", purpose="pharmacy"), RequestPreparation(self.delivery_id)]  # type: ignore[arg-type]
        return cmds

    def on_preparation_accepted(self, accepted: bool, reason: str = "") -> List[Any]:
        if self.state not in (TO_PHARMACY, WAIT_READY) or accepted:
            return []
        return self._fail(f"pharmacy_refused:{reason}")

    def on_nav_result(self, tag: int, succeeded: bool, reason: str = "") -> List[Any]:
        if tag != self.active_nav_tag:
            return self._ignore("stale_nav_result")
        if not succeeded:
            if self.state == APPROACHING:
                return self._approach_lost(f"approach_nav_failed:{reason}")
            if self._c.nav_retry < self.config.max_nav_retries:
                self._c.nav_retry += 1
                return [self._renav()]
            if self.state == SEARCH_MOVE:
                return self._next_point(f"nav_failed:{self._nav_place}")
            return self._fail(f"nav_failed:{self._nav_place}:{reason}")

        if self.state == TO_PHARMACY:
            cmds = self._go(WAIT_READY)
            cmds.append(CheckPreparation(self.delivery_id))  # type: ignore[arg-type]
            self._wait_started = None
            return cmds
        if self.state == TO_WAITING_ROOM:
            return self._next_point("no_visible_seats")
        if self.state == SEARCH_MOVE:
            self.search.observe()
            cmds = self._go(SEARCH_OBSERVE)
            cmds.append(FindTarget(self.delivery_id))  # type: ignore[arg-type]
            return cmds
        if self.state == APPROACHING:
            if self._stage == "verify":
                cmds = self._go(VERIFY_TARGET)
                cmds.append(FindTarget(self.delivery_id))  # type: ignore[arg-type]
                return cmds
            cmds = self._go(HANDOVER)
            cmds.append(Handover(self.delivery_id))  # type: ignore[arg-type]
            return cmds
        return []

    def on_preparation_status(self, status: str, now_s: float) -> List[Any]:
        if self.state != WAIT_READY:
            return self._ignore("prep_status")
        if self._wait_started is None:
            self._wait_started = now_s
        if status == "ready":
            self._c.sensor_wait = 0
            cmds = self._go(SCAN_BAG)
            cmds.append(ScanBag(self.delivery_id))  # type: ignore[arg-type]
            return cmds
        if status in ("cancelled", "unknown"):
            return self._fail(f"preparation_{status}")
        if now_s - self._wait_started >= self.config.prep_timeout_s:
            return self._fail("preparation_timeout")
        return [CheckPreparation(self.delivery_id, delay_s=self.config.prep_poll_s)]  # type: ignore[arg-type]

    def on_bag(self, ok: bool, reason: str = "") -> List[Any]:
        if self.state != SCAN_BAG:
            return self._ignore("bag")
        if ok:
            cmds = self._go(TO_WAITING_ROOM)
            cmds.append(self._nav("waiting_room", purpose="waiting_room"))
            return cmds
        if reason in ("package_mismatch", "prescription_mismatch"):
            return self._fail(f"bag_mismatch:{reason}")   # wrong bag: never retry into a delivery
        if self._wait_sensor(reason):
            return [ScanBag(self.delivery_id, delay_s=self.config.sensor_retry_s)]  # type: ignore[arg-type]
        self._c.bag += 1
        if self._c.bag >= self.config.max_scan_attempts:
            return self._fail(f"bag_unreadable:{reason}")
        return [ScanBag(self.delivery_id, delay_s=self.config.scan_retry_s)]  # type: ignore[arg-type]

    def on_find_result(self, decision: str, observation: Any = None, reason: str = "") -> List[Any]:
        """``decision`` is MATCH or HOLD from appearance matching. ``observation``
        is the target position (map frame) or ``None`` when depth/TF were invalid."""
        if self.state == SEARCH_OBSERVE:
            if decision == MATCH and observation is not None:
                return self._plan_approach("verify", observation, reason)
            if decision == MATCH:
                why = reason if reason.startswith("no_position") else "no_position"
            else:
                why = reason or "hold"
            self._c.at_point += 1
            if self._c.at_point < self.config.observations_per_point:
                return [FindTarget(self.delivery_id, delay_s=self.config.reobserve_delay_s)]  # type: ignore[arg-type]
            return self._next_point(why)
        if self.state == VERIFY_TARGET:
            if decision == MATCH and observation is not None:
                return self._plan_approach("handover", observation, reason)
            if decision == MATCH:
                detail = reason if reason.startswith("no_position") else "no_position"
                return self._approach_lost(f"verify_failed:{detail}")
            return self._approach_lost(f"verify_failed:{reason or decision}")
        return self._ignore("find_result")

    def on_approach_plan(self, goal: Any, reason: str = "") -> List[Any]:
        if self.state != PLAN_APPROACH:
            return self._ignore("approach_plan")
        if goal is None:
            return self._approach_lost(f"no_approach_goal:{reason}")
        cmds = self._go(APPROACHING, f"stage={self._stage}")
        cmds.append(self._nav(pose=goal, purpose=f"approach_{self._stage}"))
        return cmds

    def _plan_approach(self, stage: str, observation: Any, reason: str = "") -> List[Any]:
        self._stage = stage
        standoff = self.config.verify_standoff if stage == "verify" else self.config.handover_standoff
        cmds = self._go(PLAN_APPROACH, f"stage={stage} {reason}".strip())
        cmds.append(PlanApproach(self.delivery_id, observation, standoff))  # type: ignore[arg-type]
        return cmds

    def _approach_lost(self, why: str) -> List[Any]:
        self._c.approach += 1
        if self._c.approach >= self.config.max_approach_attempts:
            return self._fail(f"approach_failed:{why}")
        # Re-search from the current observation point.
        cmds: List[Any] = [CancelNavigation()]
        cmds += self._to_point(after=why)
        return cmds

    def on_handover(self, ok: bool, reason: str = "") -> List[Any]:
        if self.state != HANDOVER:
            return self._ignore("handover")
        if not ok:
            return self._approach_lost(f"handover_failed:{reason}")
        cmds = self._go(DONE, reason)
        cmds.append(self._nav(self.config.home_place, purpose="return_home"))
        return cmds
