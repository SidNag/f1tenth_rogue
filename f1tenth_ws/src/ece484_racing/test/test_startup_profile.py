import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ece484_racing.startup_profile import StartupProfile  # noqa: E402

G = 4614.0


def run(p, target, t0, t1, motor, dt=0.02):
    """Step the profile from t0 to t1 with motor(t) -> m/s. Returns [(t, cmd)]."""
    out, t = [], t0
    while t < t1:
        p.on_motor(motor(t) * G, 0, t)
        out.append((t, p.command(target, t)))
        t += dt
    return out


def test_launch_from_rest_boosts_then_decays():
    p = StartupProfile()
    p.on_engage()
    out = run(p, 1.0, 0.0, 4.0, lambda t: 0.0 if t < 0.3 else 1.0)
    cmds = dict(out)
    assert out[0][1] == 2.0                        # kick
    early = [c for t, c in out if 0.5 <= t < 0.55]
    assert early and early[0] < 2.0 + 1e-9         # ends early once moving (>=0.5 s)
    assert all(c >= 1.0 - 1e-9 for _, c in out)    # never below target while decaying
    assert abs(out[-1][1] - 1.0) < 1e-9            # back to cruise
    assert max(c for _, c in out) <= 2.0 and len(cmds) > 0


def test_no_motor_telemetry_means_stop():
    p = StartupProfile()
    assert p.command(1.0, 0.0) == 0.0
    p.on_motor(1.0 * G, 0, 0.0)
    assert p.command(1.0, 0.1) > 0
    assert p.command(1.0, 1.0) == 0.0              # telemetry 0.9 s old
    p.on_motor(0, 1, 1.0)
    assert p.command(1.0, 1.0) == 0.0              # VESC fault


def test_stall_restart_then_limit():
    p = StartupProfile()
    p.on_engage()
    out = run(p, 1.0, 0.0, 4.0, lambda t: 1.0)    # healthy launch, now cruising
    assert abs(out[-1][1] - 1.0) < 1e-9
    out = run(p, 1.0, 4.0, 14.0, lambda t: 0.0)   # motor stalls for good
    boosts = [t for (t, c), (_, c0) in zip(out[1:], out) if c == 2.0 and c0 != 2.0]
    assert len(boosts) == 2                        # two restarts, then hold zero
    assert all(c == 0.0 for t, c in out if t > 12.5)
    assert boosts[1] - boosts[0] >= 2.0            # cooldown


def test_already_moving_no_boost():
    p = StartupProfile()
    p.on_motor(0.8 * G, 0, 0.0)
    p.on_engage()
    assert p.command(1.0, 0.0) == 1.0


def test_lockout_cleared_by_new_press():
    p = StartupProfile()
    run(p, 1.0, 0.0, 14.0, lambda t: 0.0)
    assert p.locked_out
    p.reset(reset_budget=True)                     # RB released
    p.on_engage()
    p.on_motor(0, 0, 14.0)
    assert p.command(1.0, 14.0) == 2.0
