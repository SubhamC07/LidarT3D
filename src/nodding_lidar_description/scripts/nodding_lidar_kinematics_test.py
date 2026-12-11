"""Dependency-free analytical regression checks for the compact four-bar.
Run: python nodding_lidar_kinematics_test.py
"""
import math
from nodding_lidar_kinematics import crank_rocker_joint_positions


def main():
    crank_radius = 0.0304955097469
    rocker_radius = 0.036
    coupler_length = 0.092010998719
    ground_length = 0.09
    crank_zero_angle = 0.0604668184513
    lower_limit, upper_limit = -1.0471975512, 1.0471975512
    max_closure_error = 0.0
    min_rocker, max_rocker = math.inf, -math.inf
    previous_coupler = None

    neutral = crank_rocker_joint_positions(
        0.0, crank_radius, rocker_radius, coupler_length,
        ground_length, crank_zero_angle
    )
    assert abs(neutral[0]) < 1e-10
    assert abs(neutral[2]) < 1e-10

    for index in range(1441):
        phase = 2*math.pi*index/1440
        rocker, crank, coupler = crank_rocker_joint_positions(
            phase, crank_radius, rocker_radius, coupler_length,
            ground_length, crank_zero_angle
        )
        crank_angle = crank_zero_angle + phase
        crank_x = crank_radius*math.cos(crank_angle)
        crank_z = -crank_radius*math.sin(crank_angle)
        rocker_x = rocker_radius*math.cos(rocker)
        rocker_z = ground_length-rocker_radius*math.sin(rocker)
        closure_error = abs(math.hypot(
            rocker_x-crank_x, rocker_z-crank_z
        )-coupler_length)
        max_closure_error = max(max_closure_error, closure_error)
        assert closure_error < 1e-10
        assert lower_limit <= rocker <= upper_limit
        min_rocker = min(min_rocker, rocker)
        max_rocker = max(max_rocker, rocker)
        assert abs(crank-phase) < 1e-12

        coupler_angle = math.atan2(
            -(rocker_z-crank_z), rocker_x-crank_x
        )
        composed_angle = crank_angle-math.pi/2+coupler
        angle_error = math.atan2(
            math.sin(composed_angle-coupler_angle),
            math.cos(composed_angle-coupler_angle)
        )
        assert abs(angle_error) < 1e-10
        if previous_coupler is not None:
            assert abs(coupler-previous_coupler) < 0.01
        previous_coupler = coupler

    assert abs(previous_coupler+2*math.pi) < 1e-10
    assert abs(min_rocker-lower_limit) < 2e-6
    assert abs(max_rocker-upper_limit) < 2e-6
    print(
        f'1441 crank samples: maximum coupler closure error '
        f'{max_closure_error:.3g} m; rocker range '
        f'{min_rocker:.6f} to {max_rocker:.6f} rad'
    )


if __name__ == '__main__':
    main()
