from amr_control import settings as S
from amr_control.odometry_logic import OdometryLogic


def _run(seq):
    o = OdometryLogic(S.WHEEL_DIAMETER, S.ENCODER_TICKS_PER_REV)
    for left, right in seq:
        o.update(left, right, 0.0, 0.02)
    return o


def test_single_wheel_spike_is_ignored():
    real = [(1311028, 1310591), (1311148, 1376249), (1311269, 1310899), (1311388, 1310957),
            (1311509, 1311081)]
    clean = [(1311028, 1310591), (1311148, 1310711), (1311269, 1310831), (1311388, 1310957),
             (1311509, 1311081)]
    a, b = _run(real), _run(clean)
    assert abs(a.x - b.x) < 0.02


def test_normal_motion_kept():
    seq = [(i * 120, i * 120) for i in range(50)]
    o = _run(seq)
    assert o.x > 0.5
