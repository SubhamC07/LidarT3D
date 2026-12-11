"""Analytical kinematics for the compact four-bar and legacy slider-crank.

The compact design's crank angle is measured about +Y; +Y rotates +X towards -Z.
"""
from math import acos, atan2, cos, isfinite, pi, sin, sqrt


def neutral_crank_angle(radius, rod_length, slider_side=1):
    if not (isfinite(radius) and isfinite(rod_length) and 0 < radius < rod_length
            and slider_side in (-1, 1)):
        raise ValueError('Expected 0 < crank radius < rod length and slider_side +/-1')
    return -acos(slider_side * radius / (2 * rod_length))


def linkage_pose(q, radius, rod_length, pitch_radius, slider_side=1):
    """Return (crank_pin_x, crank_pin_z, slider_x, pinion_angle, rod_angle).

    Slider displacement is relative to mid-stroke; angles are in radians.
    slider_side=+1 places the slider right of the motor, -1 places it left.
    Rod angle is absolute about +Y. Backlash, elasticity, and losses are omitted.
    """
    if not (all(isfinite(v) for v in (q, radius, rod_length, pitch_radius))
            and 0 < radius < rod_length and pitch_radius > 0
            and slider_side in (-1, 1)):
        raise ValueError('Invalid crank, rod, pitch radius, or crank angle')
    x_pin = radius * cos(q)
    z_pin = -radius * sin(q)
    horizontal = sqrt(rod_length * rod_length - z_pin * z_pin)
    slider_x = x_pin + slider_side * (horizontal - rod_length)
    pinion_angle = -slider_x / pitch_radius
    acute_rod_angle = atan2(z_pin, horizontal)
    rod_angle = acute_rod_angle if slider_side == 1 else pi - acute_rod_angle
    return x_pin, z_pin, slider_x, pinion_angle, rod_angle


def joint_positions(q, radius, rod_length, pitch_radius, slider_side=1):
    """URDF positions for pinion, crank, rack, rod relative to their joint zeros."""
    q_zero = neutral_crank_angle(radius, rod_length, slider_side)
    rod_zero = linkage_pose(q_zero, radius, rod_length, pitch_radius, slider_side)[4]
    _, _, slide, pinion, rod = linkage_pose(q, radius, rod_length, pitch_radius, slider_side)
    return pinion, q - q_zero, slide, rod - q - (rod_zero - q_zero)


def crank_rocker_joint_positions(
        crank_phase, crank_radius, rocker_radius, coupler_length,
        ground_length, crank_zero_angle):
    """Return pinion, crank, and coupler joint positions for a four-bar linkage.

    The crank and rocker pivots lie on the Z axis, the crank is below the
    rocker, and both links rotate about +Y. The positive circle-intersection
    branch matches the supplied compact-lidar neutral pose.
    """
    dimensions = (crank_phase, crank_radius, rocker_radius, coupler_length,
                  ground_length, crank_zero_angle)
    if not (all(isfinite(value) for value in dimensions)
            and crank_radius > 0 and rocker_radius > 0
            and coupler_length > 0 and ground_length > 0):
        raise ValueError('Invalid crank-rocker angle or link dimensions')

    crank_angle = crank_zero_angle + crank_phase
    crank_x = crank_radius * cos(crank_angle)
    crank_z = -crank_radius * sin(crank_angle)
    center_x = crank_x
    center_z = crank_z - ground_length
    center_distance = sqrt(center_x * center_x + center_z * center_z)
    if center_distance == 0:
        raise ValueError('Crank and rocker pivots coincide')

    along = (rocker_radius * rocker_radius + center_distance * center_distance
             - coupler_length * coupler_length) / (2 * center_distance)
    height_squared = rocker_radius * rocker_radius - along * along
    if height_squared < -1e-12:
        raise ValueError('Crank-rocker links cannot reach this crank angle')
    height = sqrt(max(0.0, height_squared))
    unit_x = center_x / center_distance
    unit_z = center_z / center_distance
    rocker_x = along * unit_x - height * unit_z
    rocker_z = ground_length + along * unit_z + height * unit_x

    rocker_angle = atan2(-(rocker_z - ground_length), rocker_x)
    coupler_angle = atan2(-(rocker_z - crank_z), rocker_x - crank_x)
    coupler_joint = coupler_angle - crank_angle + pi / 2
    return rocker_angle, crank_phase, coupler_joint
