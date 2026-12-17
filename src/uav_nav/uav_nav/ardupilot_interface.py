from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff

from uav_nav.interfaces import ARM_SERVICE, MODE_SERVICE, TAKEOFF_SERVICE

GUIDED_MODE = 4
LAND_MODE = 9


class ServiceCall:

    def __init__(self, client, request, accepted):
        self.client = client
        self.request = request
        self.accepted = accepted
        self.attempts = 0
        self.future = None
        self.sent_at = 0.0
        self.retry_at = 0.0
        self.error = ""


class ArduPilotInterface:

    def __init__(self, node, takeoff_alt, max_attempts=3, timeout_sec=5.0, retry_interval_sec=1.0):
        self.max_attempts = max_attempts
        self.timeout_sec = timeout_sec
        self.retry_interval_sec = retry_interval_sec
        self.mode_client = node.create_client(ModeSwitch, MODE_SERVICE)
        self.arm_client = node.create_client(ArmMotors, ARM_SERVICE)
        self.takeoff_client = node.create_client(Takeoff, TAKEOFF_SERVICE)
        self.calls = {
            "guided": ServiceCall(self.mode_client, ModeSwitch.Request(mode=GUIDED_MODE), lambda r: r.status),
            "arm": ServiceCall(self.arm_client, ArmMotors.Request(arm=True), lambda r: r.result),
            "takeoff": ServiceCall(self.takeoff_client, Takeoff.Request(alt=float(takeoff_alt)), lambda r: r.status),
            "land": ServiceCall(self.mode_client, ModeSwitch.Request(mode=LAND_MODE), lambda r: r.status),
        }

    def missing_services(self):
        clients = (self.mode_client, self.arm_client, self.takeoff_client)
        return [c.srv_name for c in clients if not c.service_is_ready()]

    def call(self, name, now):
        c = self.calls[name]
        if c.future is not None:
            if c.future.done():
                result = c.future.result()
                c.future = None
                if result is not None and c.accepted(result):
                    return True
                c.error = "rejected"
            elif now - c.sent_at > self.timeout_sec:
                c.client.remove_pending_request(c.future)
                c.future = None
                c.error = "timeout"
            else:
                return None
            if c.attempts >= self.max_attempts:
                return False
            c.retry_at = now + self.retry_interval_sec
        if now >= c.retry_at:
            c.attempts += 1
            c.sent_at = now
            c.future = c.client.call_async(c.request)
        return None
