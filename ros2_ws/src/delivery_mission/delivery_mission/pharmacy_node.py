"""Virtual pharmacy as ROS 2 services (no web server; docs/architecture.md).

Services /pharmacy/request_preparation, /pharmacy/get_status,
         /pharmacy/verify_bag, /pharmacy/cancel
Preparation time runs on the node clock (sim time when use_sim_time=true).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from delivery_interfaces.srv import CancelPreparation, GetPreparationStatus, RequestPreparation, VerifyBag
from delivery_mission.core.payloads import PayloadError, parse_prescription
from delivery_mission.core.pharmacy import VirtualPharmacy


class PharmacyNode(Node):
    def __init__(self):
        super().__init__("virtual_pharmacy")
        self.declare_parameter("prep_time_s", 20.0)
        self.pharmacy = VirtualPharmacy(self.get_parameter("prep_time_s").value)
        self.create_service(RequestPreparation, "/pharmacy/request_preparation", self._request)
        self.create_service(GetPreparationStatus, "/pharmacy/get_status", self._status)
        self.create_service(VerifyBag, "/pharmacy/verify_bag", self._verify)
        self.create_service(CancelPreparation, "/pharmacy/cancel", self._cancel)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _request(self, req, res):
        try:
            rx = parse_prescription(req.prescription_payload)
        except PayloadError as exc:
            res.accepted, res.reason = False, f"bad_prescription:{exc.reason}"
            return res
        res.accepted = self.pharmacy.request(req.delivery_id, rx, self._now())
        res.reason = "ok" if res.accepted else "duplicate_or_conflict"
        self.get_logger().info(f"preparation {req.delivery_id} {rx.prescription_id}: {res.reason}")
        return res

    def _status(self, req, res):
        res.status = self.pharmacy.status(req.delivery_id, self._now())
        return res

    def _verify(self, req, res):
        check = self.pharmacy.verify_and_load(req.delivery_id, req.scanned_payload, self._now())
        res.ok, res.reason = check.ok, check.reason
        self.get_logger().info(f"bag check {req.delivery_id}: {check.reason}")
        return res

    def _cancel(self, req, res):
        res.cancelled = self.pharmacy.cancel(req.delivery_id)
        return res


def main():
    rclpy.init()
    node = PharmacyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
