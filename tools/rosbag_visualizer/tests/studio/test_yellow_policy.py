from params import parameters
from telemetry import YellowLatch, log_event


def test_new_policy_never_stops_on_fixed_count():
    params = parameters(enable_visual_finish_stop=True, yellow_permanent_count=2,
                        yellow_stop_duration=0.2, yellow_clear_frames=1)
    latch = YellowLatch(params)
    latch.start(True)
    t = 0
    for line in range(4):
        assert latch.update(t, True)
        t += 0.05
        latch.update(t, False)
        t += 0.05
        latch.update(t, False)
        t += 0.05
    assert latch.count == 4
    assert latch.final is False


def test_legacy_policy_stops_on_fixed_count():
    params = parameters(enable_visual_finish_stop=False, yellow_permanent_count=2,
                        yellow_stop_duration=0.2, yellow_clear_frames=1)
    latch = YellowLatch(params)
    latch.start(True)
    t = 0
    final = False
    for line in range(2):
        events = latch.update(t, True)
        final = final or any(event[0] == "yellow_pixel_permanent" for event in events)
        t += 0.05
        latch.update(t, False)
        t += 0.05
        latch.update(t, False)
        t += 0.05
    assert latch.count == 2
    assert final is True
    assert latch.final is True


def test_old_yellow_log_formats():
    assert log_event("New yellow line detected! Count: 2/4") == ("yellow_trigger", 2, 4,
        "New yellow line detected! Count: 2/4")
    assert log_event("yellow line detected! count=3")[1:] == (3, None, "yellow line detected! count=3")
