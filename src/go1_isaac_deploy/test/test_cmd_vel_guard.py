"""The guard declares cmd_vel stale only after its timeout."""

from go1_isaac_deploy.cmd_vel_guard import Guard


def test_stale_before_any_command():
    assert Guard(0.5).stale(now=100.0)


def test_fresh_within_timeout():
    guard = Guard(0.5)
    guard.received(10.0)
    assert not guard.stale(10.4)


def test_stale_after_timeout():
    guard = Guard(0.5)
    guard.received(10.0)
    assert guard.stale(10.6)


def test_new_command_refreshes():
    guard = Guard(0.5)
    guard.received(10.0)
    guard.received(11.0)
    assert not guard.stale(11.3)
