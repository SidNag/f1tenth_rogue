import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ece484_racing.safety_monitor import SafetyMonitor  # noqa: E402


def drive(m, t0, t1, loc_v, motor_v, cmd=1.0, state='cruise', mo=(0.0, 0.0, 0.0), fit=0.02):
    t, x, ok = t0, 0.0, True
    while t < t1 and ok:
        m.on_loc_quality(t, fit=fit)
        ok = m.check(t, (x, 0.0, 0.0), mo, motor_v, cmd, state, True)
        x += loc_v * 0.02
        t += 0.02
    return ok, t


def test_agreeing_speeds_ok():
    m = SafetyMonitor()
    ok, _ = drive(m, 0.0, 3.0, 1.0, 1.0)
    assert ok and m.tripped is None


def test_crash_signature_trips():
    m = SafetyMonitor()
    ok, t = drive(m, 0.0, 3.0, 1.2, 0.1)          # car moving, wheels say ~0
    assert not ok and 'motor says' in m.tripped and t < 1.2


def test_boost_ignored_for_speed_mismatch():
    m = SafetyMonitor()
    ok, _ = drive(m, 0.0, 0.8, 0.2, 1.5, cmd=2.0, state='boost')
    assert ok


def test_runaway_trips():
    m = SafetyMonitor()
    ok, _ = drive(m, 0.0, 2.0, 2.0, 2.0, cmd=1.0)
    assert not ok and 'commanding' in m.tripped


def test_loc_jump_and_latch_until_reset():
    m = SafetyMonitor()
    m.on_loc_quality(0.0, fit=0.02)
    assert m.check(0.0, (0, 0, 0), (0.0, 0.0, 0.0), 1.0, 1.0, 'cruise', True)
    assert not m.check(0.02, (0, 0, 0), (0.4, 0.0, 0.0), 1.0, 1.0, 'cruise', True)
    assert not m.check(0.04, (0, 0, 0), (0.4, 0.0, 0.0), 0.0, 0.0, 'cruise', False)   # latched
    m.reset()
    assert m.check(0.06, (0, 0, 0), (0.4, 0.0, 0.0), 0.0, 0.0, 'cruise', False)


def test_jump_while_parked_is_fine():
    m = SafetyMonitor()
    assert m.check(0.0, None, (0.0, 0.0, 0.0), 0.0, 0.0, 'cruise', False)
    assert m.check(0.1, None, (1.0, 0.0, 0.5), 0.0, 0.0, 'cruise', False)   # 2D pose estimate


def test_stale_and_poor_localization():
    m = SafetyMonitor()
    m.on_loc_quality(0.0, fit=0.02)
    assert not m.check(1.0, None, None, 0.8, 1.0, 'cruise', True)
    assert 'not updating' in m.tripped
    m = SafetyMonitor()
    ok, _ = drive(m, 0.0, 1.0, 1.0, 1.0, fit=0.1)
    assert not ok and 'quality' in m.tripped
