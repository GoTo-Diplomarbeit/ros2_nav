from goto.startup.startup_node import StartupNode


class FakeClient:
    def __init__(self):
        self.ready = False
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        return FakeFuture()


class FakeFuture:
    def add_done_callback(self, callback):
        pass


class FakeTimer:
    def __init__(self):
        self.cancelled = False

    def cancel(self):
        self.cancelled = True


def test_starts_hotspot_when_service_becomes_available():
    startup = StartupNode.__new__(StartupNode)
    startup.hotspot_client = FakeClient()
    startup._hotspot_timer = FakeTimer()

    startup._start_hotspot_when_ready()
    assert startup.hotspot_client.requests == []
    assert not startup._hotspot_timer.cancelled

    startup.hotspot_client.ready = True
    startup._start_hotspot_when_ready()

    assert len(startup.hotspot_client.requests) == 1
    assert startup.hotspot_client.requests[0].data is True
    assert startup._hotspot_timer.cancelled
