"""Horizontal wind from synchronized, idealized own-aircraft measurements."""

import math


def air_velocity_ne(state):
    """Project the measured air-relative velocity into local north/east axes."""
    alpha = math.radians(state["angle_of_attack_deg"])
    beta = math.radians(state["sideslip_deg"])
    roll = math.radians(state["bank_deg"])
    pitch = math.radians(state["pitch_deg"])
    heading = math.radians(state["heading_deg"])
    speed = state["airspeed_m_s"]
    forward = speed * math.cos(alpha) * math.cos(beta)
    right = speed * math.sin(beta)
    down = speed * math.sin(alpha) * math.cos(beta)
    level_right = math.cos(roll) * right - math.sin(roll) * down
    rolled_down = math.sin(roll) * right + math.cos(roll) * down
    level_forward = math.cos(pitch) * forward + math.sin(pitch) * rolled_down
    return (math.cos(heading) * level_forward - math.sin(heading) * level_right,
            math.sin(heading) * level_forward + math.cos(heading) * level_right)


def estimate_wind_ne(previous, state, air_ne, weight):
    measured = (state["north_speed_m_s"] - air_ne[0], state["east_speed_m_s"] - air_ne[1])
    return tuple(prior + weight * (sample - prior) for prior, sample in zip(previous, measured, strict=True))


def wind_corrected_velocity(speed, course, slope, wind_ne):
    speed = max(0., speed)
    horizontal = speed * math.cos(slope)
    return (horizontal * math.cos(course) - wind_ne[0],
            horizontal * math.sin(course) - wind_ne[1],
            speed * math.sin(slope))
