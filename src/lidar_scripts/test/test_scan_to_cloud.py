import math
from types import SimpleNamespace

from lidar_scripts.scan_to_cloud import (
    CrankCycleAccumulator,
    RevolutionPointAccumulator,
    transform_point,
)


def test_transform_point_applies_rotation_and_translation():
    transform = SimpleNamespace(
        translation=SimpleNamespace(x=1.0, y=2.0, z=3.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sqrt(0.5), w=math.sqrt(0.5)),
    )

    point = transform_point((1.0, 0.0, 0.0), transform)

    assert all(
        math.isclose(actual, expected, abs_tol=1e-12)
        for actual, expected in zip(point, (1.0, 3.0, 3.0))
    )


def test_cycle_accumulator_detects_forward_revolution():
    accumulator = CrankCycleAccumulator()

    assert not accumulator.update(0.0)
    assert not accumulator.update(math.pi)
    assert accumulator.update(2 * math.pi)
    assert math.isclose(accumulator.progress, 0.0, abs_tol=1e-12)


def test_cycle_accumulator_detects_reverse_revolution():
    accumulator = CrankCycleAccumulator()

    assert not accumulator.update(0.0)
    assert not accumulator.update(-math.pi)
    assert accumulator.update(-2 * math.pi)


def test_point_accumulator_grows_live_until_requested_revolutions():
    accumulator = RevolutionPointAccumulator(2)

    assert accumulator.add_scan([(1.0, 2.0, 3.0)])
    assert accumulator.points == [(1.0, 2.0, 3.0)]
    assert not accumulator.complete_revolution()
    assert accumulator.add_scan([(4.0, 5.0, 6.0)])
    assert accumulator.points == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)]
    assert accumulator.complete_revolution()
    assert accumulator.finished
    assert not accumulator.complete_revolution()
    assert not accumulator.add_scan([(7.0, 8.0, 9.0)])
    assert accumulator.points == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)]
