"""With no RC receiver, every RC override must set all four sticks and never be released."""

from ground.link.mavlink_link import MavLink


class _Mav:
    def __init__(self):
        self.sent = []

    def rc_channels_override_send(self, *args):
        self.sent.append(args)


class _Conn:
    target_system, target_component = 1, 1

    def __init__(self):
        self.mav = _Mav()


def _link():
    link = MavLink.__new__(MavLink)
    import threading

    link._send_lock = threading.Lock()
    link._sticks = (1500, 1500, 1500, 1500)
    link.conn = _Conn()
    return link


def test_throttle_override_centres_other_sticks():
    link = _link()
    link.rc_throttle(1800)
    _, _, roll, pitch, thr, yaw, *rest = link.conn.mav.sent[-1]
    assert (roll, pitch, thr, yaw) == (1500, 1500, 1800, 1500)
    assert all(v == 65535 for v in rest)


def test_throttle_zero_means_neutral_never_release():
    link = _link()
    link.rc_throttle(1800)
    link.rc_throttle(0)
    assert link.conn.mav.sent[-1][2:6] == (1500, 1500, 1500, 1500)
    assert link._sticks == (1500, 1500, 1500, 1500)          # keepalive re-sends neutral, not garbage


def test_sticks_are_clamped():
    link = _link()
    link.rc_sticks(roll=2600, pitch=200)
    assert link.conn.mav.sent[-1][2:4] == (2000, 1000)


def test_rc_sticks_passes_through():
    link = _link()
    link.rc_sticks(roll=1400, pitch=1600, throttle=1500, yaw=1550)
    assert link.conn.mav.sent[-1][2:6] == (1400, 1600, 1500, 1550)
