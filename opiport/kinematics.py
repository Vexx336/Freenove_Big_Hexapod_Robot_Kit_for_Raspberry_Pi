#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""kinematics.py — per-leg yaw coefficients for translation vs rotation.

WHY THIS MATTERS (the thing that makes gait work or fail)

This robot's legs splay out RADIALLY from the chassis. Yaw is a rotation about
the vertical axis, so a yaw change moves the foot TANGENTIALLY -- perpendicular
to that leg's radial direction, in an arc at its radius.

  * A LEG ON THE SIDE (theta = +-90 deg): tangential direction is FORE/AFT.
    Yaw it and the foot moves forward or back. Good for walking.

  * A LEG AT THE FRONT OR BACK (theta = 0 or 180): tangential direction is
    LEFT/RIGHT. Yaw it and the foot moves SIDEWAYS, not forward. Yawing these
    legs in a "forward" gait just scrubs them across the floor.

So "swing every leg by the same yaw amount" does NOT walk forward. It scrubs
the front and back legs sideways and yaws the body.

For a body translation along +x (forward), a foot at angle theta must move by
-R*delta in the tangential direction t = (-sin theta, cos theta). Requiring the
component along -x gives, per leg:

    delta_i = -(stride / R) * sin(theta_i)

i.e. legs on the LEFT and RIGHT sides need OPPOSITE yaw signs, and front/back
legs need almost none. Gain = |sin theta|: 1.0 at the sides, 0.866 at +-60 deg,
0 at the very front/back.

For rotation in place (spin) every foot must move tangentially the SAME way
round, so a spin uses a UNIFORM yaw delta on all six.
"""
import math

# Layout confirmed by Doc:
#         BACK
#   leg3(R)   leg4(L)
#   leg2(R)   leg5(L)
#   leg1(R)   leg6(L)
#         FRONT
# theta measured CCW from +x (front). Right-hand legs land at negative angles.
LEG_THETA_DEG = {
    "leg1": -60.0,   # front right
    "leg2": -90.0,   # middle right
    "leg3": -120.0,  # back right
    "leg6":  60.0,   # front left
    "leg5":  90.0,   # middle left
    "leg4":  120.0,  # back left
}
ORDER = ["leg1", "leg2", "leg3", "leg6", "leg5", "leg4"]


def fore_gain(leg):
    """Signed yaw gain for FORWARD motion. Right side negative, left positive."""
    return math.sin(math.radians(LEG_THETA_DEG[leg]))


def strafe_gain(leg):
    """Signed yaw gain for a LEFT (+y) strafe."""
    return math.cos(math.radians(LEG_THETA_DEG[leg]))


def describe():
    print("per-leg yaw gains (magnitude 1.0 = pure tangential, best)")
    print("  %-5s %8s %8s" % ("leg", "fore", "strafe"))
    for leg in ORDER:
        print("  %-5s %8.3f %8.3f" % (leg, fore_gain(leg), strafe_gain(leg)))
    print()
    print("  front/back legs have |fore| = 0.866, side legs 1.0")
    print("  -> same yaw on all six scrubs the front/back legs sideways")
    print("  -> forward gait MUST use these signs, not a flat delta")


if __name__ == "__main__":
    describe()