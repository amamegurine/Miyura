# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Simple-mode semantic sliders <-> Schema v2 SI fields. Pure scalar formulas, no tables:
  stiff <-> soft  swing period T in [0.18 s, 1.2 s], log interpolation; omega = 2 pi / T  -> chain.stiffness_rate
  settle          damping ratio zeta in [0.5, 1.0]; lambda = 2 zeta omega               -> chain.damping_rate
  floaty          gravity_scale 1.0 -> 0.4 and root_linear_inertia_scale 0.5 -> 1.0, linked
  swing cap       cone_limit_rad 0.5 / 0.7 / 1.0 with angle_limit_softness 0.6
A field the slider cannot reproduce (edited in pro mode) is reported as customised; moving the slider overwrites it."""
import math

T_MIN, T_MAX = 0.18, 1.2
ZETA_MIN, ZETA_MAX = 0.5, 1.0
GRAV_HI, GRAV_LO = 1.0, 0.4
LIN_LO, LIN_HI = 0.5, 1.0
SWING = {"small": 0.5, "mid": 0.7, "large": 1.0}
SWING_SOFT = 0.6
_EPS = 1e-3


def omega_of(soft):
    return 2.0 * math.pi / (T_MIN * (T_MAX / T_MIN) ** min(max(soft, 0.0), 1.0))


def soft_of(omega):
    return math.log((2.0 * math.pi / max(omega, 1e-6)) / T_MIN) / math.log(T_MAX / T_MIN)


def zeta_of(settle):
    return ZETA_MIN + (ZETA_MAX - ZETA_MIN) * min(max(settle, 0.0), 1.0)


def settle_of(zeta):
    return (zeta - ZETA_MIN) / (ZETA_MAX - ZETA_MIN)


def float_fields(floaty):
    s = min(max(floaty, 0.0), 1.0)
    return GRAV_HI + (GRAV_LO - GRAV_HI) * s, LIN_LO + (LIN_HI - LIN_LO) * s


def floaty_of(gravity):
    return (gravity - GRAV_HI) / (GRAV_LO - GRAV_HI)


def swing_of(cone):
    return min(SWING, key=lambda k: abs(SWING[k] - cone))


def from_fields(omega, zeta, gravity, lin, cone, soft):
    """Slider positions (clamped) and the set of sliders whose fields lie off the simple-mode manifold."""
    s, z, f = soft_of(omega), settle_of(zeta), floaty_of(gravity)
    custom = set()
    if not -_EPS <= s <= 1 + _EPS:
        custom.add("s_soft")
    if not -_EPS <= z <= 1 + _EPS:
        custom.add("s_settle")
    if not -_EPS <= f <= 1 + _EPS or abs(float_fields(f)[1] - lin) > _EPS:
        custom.add("s_float")
    k = swing_of(cone)
    if abs(SWING[k] - cone) > _EPS or abs(soft - SWING_SOFT) > _EPS:
        custom.add("s_swing")
    clamp = lambda v: min(max(v, 0.0), 1.0)  # noqa: E731
    return {"s_soft": clamp(s), "s_settle": clamp(z), "s_float": clamp(f), "s_swing": k}, custom
