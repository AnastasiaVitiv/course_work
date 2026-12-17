from types import SimpleNamespace

from uav_nav.ardupilot_interface import ArduPilotInterface


class FakeFuture:

    def __init__(self, result):
        self.value = result

    def done(self):
        return self.value is not None

    def result(self):
        return self.value


class FakeClient:

    def __init__(self, replies):
        self.replies = list(replies)
        self.sent = 0
        self.removed = 0
        self.srv_name = "fake"

    def call_async(self, request):
        self.sent += 1
        return FakeFuture(self.replies.pop(0))

    def remove_pending_request(self, future):
        self.removed += 1

    def service_is_ready(self):
        return True


def make_interface(replies):
    client = FakeClient(replies)
    node = SimpleNamespace(create_client=lambda srv_type, name: client)
    return ArduPilotInterface(node, 1.5, max_attempts=3, timeout_sec=5.0, retry_interval_sec=1.0), client


def run(ap, name, times):
    results = [ap.call(name, t) for t in times]
    return [r for r in results if r is not None]


def test_accepted_on_first_attempt():
    ap, client = make_interface([SimpleNamespace(status=True)])
    assert run(ap, "guided", [0.0, 0.1]) == [True]
    assert client.sent == 1


def test_rejected_request_is_retried_and_then_accepted():
    ap, client = make_interface([SimpleNamespace(result=False), SimpleNamespace(result=True)])
    assert run(ap, "arm", [0.0, 0.1, 0.5, 1.2, 1.3]) == [True]
    assert client.sent == 2


def test_fails_after_max_attempts():
    ap, client = make_interface([SimpleNamespace(status=False)] * 3)
    assert run(ap, "takeoff", [0.0, 0.1, 1.2, 1.3, 2.4, 2.5]) == [False]
    assert client.sent == 3
    assert ap.calls["takeoff"].error == "rejected"


def test_timeout_cancels_request_and_retries():
    ap, client = make_interface([None, SimpleNamespace(status=True)])
    assert run(ap, "land", [0.0, 3.0, 5.5, 6.6, 6.7]) == [True]
    assert client.removed == 1 and client.sent == 2
