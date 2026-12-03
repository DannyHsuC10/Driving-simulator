# SPDX-License-Identifier: GPL-3.0-only
"""Scalar MF6.1.2 hot path adapted from Vehicle14DOFLab/_vendor/pacejka.

The live solver evaluates four contacts at a time. Scalar math avoids dispatching
separate NumPy operations for four elements. The original tire class remains the
fallback for inputs outside this path.
"""

from math import atan, cos, exp, hypot, pi, sin, sqrt, tan, ulp

import numpy as np

from Vehicle14DOFLab.model import SLIP_REFERENCE_SPEED, Tires


def sign(value):
    return (value > 0.) - (value < 0.)


def magic_argument(argument, curvature):
    return atan(argument - curvature * (argument - atan(argument)))


def longitudinal(mf, load, dfz, dpi, slip, alpha_star, inclination, gamma):
    cx = mf.PCX1 * mf.LCX
    mux = (mf.LMUX * (mf.PDX1 + mf.PDX2 * dfz)
           * (1 + mf.PPX3 * dpi + mf.PPX4 * dpi**2) * (1 - mf.PDX3 * inclination**2))
    dx = mux * load
    svx = 10 * mf.LMUX / (1 + 9 * mf.LMUX) * mf.LVX * load * (mf.PVX1 + mf.PVX2 * dfz)
    kappax = slip + mf.LHX * (mf.PHX1 + mf.PHX2 * dfz)
    ex = mf.LEX * (mf.PEX1 + mf.PEX2 * dfz + mf.PEX3 * dfz**2) * (1 - mf.PEX4 * sign(kappax))
    kxk = (mf.LKX * load * (mf.PKX1 + mf.PKX2 * dfz) * exp(mf.PKX3 * dfz)
           * (1 + mf.PPX1 * dpi + mf.PPX2 * dpi**2))
    bx = kxk / (cx * dx + ulp(kxk))
    fx0 = dx * sin(cx * magic_argument(bx * kappax, ex)) + svx

    exa = mf.REX1 + mf.REX2 * dfz
    bxa = mf.LXAL * (mf.RBX1 + mf.RBX3 * gamma**2) * cos(atan(mf.RBX2 * slip))
    gxa = (cos(mf.RCX1 * magic_argument(bxa * (alpha_star + mf.RHX1), exa))
           / cos(mf.RCX1 * magic_argument(bxa * mf.RHX1, exa)))
    return gxa * fx0, kxk


def lateral(mf, load, fz0, dfz, dpi, slip, alpha, alpha_star, gamma):
    gamma2 = gamma**2
    cy = mf.LCY * mf.PCY1
    muy = ((mf.PDY1 + mf.PDY2 * dfz) * (1 + mf.PPY3 * dpi + mf.PPY4 * dpi**2)
           * (1 - mf.PDY3 * gamma2) * mf.LMUY)
    dy = muy * load
    load_ratio = load / fz0 / ((mf.PKY2 + mf.PKY5 * gamma2) * (1 + mf.PPY2 * dpi))
    kya = (mf.PKY1 * fz0 * (1 + mf.PPY1 * dpi) * (1 - mf.PKY3 * abs(gamma))
           * sin(mf.PKY4 * atan(load_ratio)) * mf.LKY)
    kya_prime = kya + (-ulp(kya) if kya < 0. else ulp(kya))
    svyg = mf.LKYC * mf.LMUY * load * (mf.PVY3 + mf.PVY4 * dfz) * gamma
    kyg0 = load * (mf.PKY6 + mf.PKY7 * dfz) * (1 + mf.PPY5 * dpi) * mf.LKYC
    svy = mf.LMUY * mf.LVY * load * (mf.PVY1 + mf.PVY2 * dfz) + svyg
    shy = mf.LHY * (mf.PHY1 + mf.PHY2 * dfz) + (kyg0 * gamma - svyg) / kya_prime
    ey = (mf.PEY1 + mf.PEY2 * dfz) * (1 + mf.PEY5 * gamma2
          - (mf.PEY3 + mf.PEY4 * gamma) * sign(alpha)) * mf.LEY
    by = kya / (cy * dy + (-ulp(cy) if cy < 0. else ulp(cy)))
    fy0 = dy * sin(cy * magic_argument(by * (alpha + shy), ey)) + svy

    byk = mf.LYKA * (mf.RBY1 + mf.RBY4 * gamma2) * cos(atan(mf.RBY2 * (alpha_star - mf.RBY3)))
    dvyk = (muy * load * (mf.RVY1 + mf.RVY2 * dfz + mf.RVY3 * gamma)
            * cos(atan(mf.RVY4 * alpha_star)))
    eyk = mf.REY1 + mf.REY2 * dfz
    shyk = mf.RHY1 + mf.RHY2 * dfz
    svyk = mf.LVYKA * dvyk * sin(mf.RVY5 * atan(mf.RVY6 * slip))
    gyk = (cos(mf.RCY1 * magic_argument(byk * (slip + shyk), eyk))
           / cos(mf.RCY1 * magic_argument(byk * shyk, eyk)))
    fy_prime = gyk * fy0
    return fy_prime + svyk, fy_prime, kya_prime, by, cy, shy, svy


def contact(mf, radius, load, pressure_delta, alpha, slip, inclination, speed):
    fz0 = mf.LFZO * mf.FNOMIN
    dfz = (load - fz0) / fz0
    gamma = sin(inclination)
    # The live fit passes a positive reference speed to all three models.
    alpha_star = tan(alpha)
    contact_speed = hypot(speed, -speed * alpha_star)
    alpha_cos = speed / (contact_speed + ulp(contact_speed))
    dpi = pressure_delta
    fx, kxk = longitudinal(mf, load, dfz, dpi, slip, alpha_star, inclination, gamma)
    fy, _, kya_prime, *_ = lateral(mf, load, fz0, dfz, dpi, slip, alpha, alpha_star, gamma)
    _, fy_prime, kya_zero, by_zero, cy, shy_zero, svy_zero = lateral(
        mf, load, fz0, dfz, dpi, slip, alpha, alpha_star, 0.)

    # Aligning moment, equations 4.E71–4.E78. The reference uses zero-camber
    # lateral terms for the trail and actual camber for the force lever arm.
    alphar = alpha_star + (shy_zero + svy_zero / kya_zero)
    alphat = alpha_star + (mf.QHZ1 + mf.QHZ2 * dfz + (mf.QHZ3 + mf.QHZ4 * dfz) * gamma)
    bt = ((mf.QBZ1 + mf.QBZ2 * dfz + mf.QBZ3 * dfz**2)
          * (1 + mf.QBZ4 * gamma + mf.QBZ5 * abs(gamma)) * mf.LKY / mf.LMUY)
    ct = mf.QCZ1
    dt = (load * (radius / fz0) * (mf.QDZ1 + mf.QDZ2 * dfz) * (1 - mf.PPZ1 * dpi)
          * mf.LTR * (1 + mf.QDZ3 * abs(gamma) + mf.QDZ4 * gamma**2))
    et = ((mf.QEZ1 + mf.QEZ2 * dfz + mf.QEZ3 * dfz**2)
          * (1 + (mf.QEZ4 + mf.QEZ5 * gamma) * (2 / pi) * atan(bt * ct * alphat)))
    br = mf.QBZ9 * mf.LKY / mf.LMUY + mf.QBZ10 * by_zero * cy
    dr = (load * radius * ((mf.QDZ6 + mf.QDZ7 * dfz) * mf.LRES
          + ((mf.QDZ8 + mf.QDZ9 * dfz) * (1 + mf.PPZ2 * dpi)
             + (mf.QDZ10 + mf.QDZ11 * dfz) * abs(gamma)) * gamma * mf.LKZC) * mf.LMUY * alpha_cos)
    stiffness_slip = (kxk / kya_prime)**2 * slip**2
    ar = sqrt(alphar**2 + stiffness_slip) * sign(alphar)
    at = sqrt(alphat**2 + stiffness_slip) * sign(alphat)
    arm = radius * (mf.SSZ1 + mf.SSZ2 * fy / fz0 + (mf.SSZ3 + mf.SSZ4 * dfz) * gamma) * mf.LS
    mzr = dr * cos(atan(br * ar)) * alpha_cos
    trail = dt * cos(ct * magic_argument(bt * at, et)) * alpha_cos
    return fx, fy, -trail * fy_prime + mzr + arm * fx


class LiveTires(Tires):
    def __init__(self, tires):
        self.params = tires.params
        self.pressure = tires.pressure
        self.contact = tires.contact
        self.unloaded_radius = tires.unloaded_radius
        self.mirror = tires.mirror
        mf = self.contact
        self.pressure_delta = ((self.pressure - mf.NOMPRES) / mf.NOMPRES).tolist()
        self.radius = float(mf.Ro[0])

    def forces(self, fz, forward, lateral_speed, tread_speed, inclination):
        speed = np.maximum(np.abs(forward), SLIP_REFERENCE_SPEED)
        slip = (tread_speed - forward) / speed
        angle = np.arctan2(lateral_speed, speed)
        blend = np.minimum(1., np.abs(forward) / SLIP_REFERENCE_SPEED)
        blend = blend**2 * (3. - 2. * blend)
        demand = np.array([12. * slip, -10. * np.tan(angle)])
        low_speed = demand * fz / np.maximum(1., np.linalg.norm(demand, axis=0))
        if not np.any(blend * fz):
            return low_speed[0], low_speed[1], np.zeros(4), slip, angle

        p = self.params
        fit_load = np.clip(fz, p["FZMIN"], p["FZMAX"])
        fit_angle = np.clip(angle * self.mirror, p["ALPMIN"], p["ALPMAX"])
        fit_slip = np.clip(slip, p["KPUMIN"], p["KPUMAX"])
        fit_camber = self.fit_inclination(inclination)
        if not np.isfinite([fit_load, fit_angle, fit_slip, fit_camber, speed]).all() or fit_load.min() < 0.:
            return super().forces(fz, forward, lateral_speed, tread_speed, inclination)
        try:
            fx, fy, mz = np.asarray([
                contact(self.contact, self.radius, *channel)
                for channel in zip(fit_load.tolist(), self.pressure_delta, fit_angle.tolist(),
                                   fit_slip.tolist(), fit_camber.tolist(), speed.tolist())
            ]).T
        except (ArithmeticError, ValueError):
            return super().forces(fz, forward, lateral_speed, tread_speed, inclination)
        if not np.isfinite([fx, fy, mz]).all():
            return super().forces(fz, forward, lateral_speed, tread_speed, inclination)
        scale = np.minimum(1., fz / fit_load) * blend
        return (fx * scale + low_speed[0] * (1. - blend),
                fy * self.mirror * scale + low_speed[1] * (1. - blend),
                mz * self.mirror * scale, slip, angle)
