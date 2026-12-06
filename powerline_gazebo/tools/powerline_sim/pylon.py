"""Parametric model of a lattice transmission tower (опора ЛЭП).

Dimensions follow the task statement exactly:
  * total height           1.50 m
  * base square            0.60 x 0.60 m
  * top square             0.20 x 0.20 m
  * two crossarm levels    z = 1.20 m and z = 0.90 m
  * console tips span      1.20 m (y = +-0.60 m)
  * front plate            0.20 x 0.20 m, centre at z = 0.60 m

Local frame: the tower stands on z = 0, the front (blue plate) face looks
along +X, crossarms are aligned with Y.  Insulator position numbers are
defined as seen by an observer standing in front of the tower (at +X
looking towards -X): 1 = top right, 2 = top left, 3 = bottom left,
4 = bottom right.  For such an observer +Y is on the right, so in local
coordinates
  1 -> (0, +0.60, 1.20)   2 -> (0, -0.60, 1.20)
  3 -> (0, -0.60, 0.90)   4 -> (0, +0.60, 0.90)
"""

from .sdf import ModelBuilder

HEIGHT = 1.50
BASE_HALF = 0.30
TOP_HALF = 0.10
CROSSARM_Z = (1.20, 0.90)
CROSSARM_HALF = 0.60
PLATE_SIZE = 0.20
PLATE_Z = 0.60
PLATE_THICKNESS = 0.004

# insulator attachment points in the tower frame, keyed by number
INSULATOR_ANCHORS = {
    1: (0.0, +CROSSARM_HALF, CROSSARM_Z[0]),
    2: (0.0, -CROSSARM_HALF, CROSSARM_Z[0]),
    3: (0.0, -CROSSARM_HALF, CROSSARM_Z[1]),
    4: (0.0, +CROSSARM_HALF, CROSSARM_Z[1]),
}

LEG_THICKNESS = 0.045
BRACE_THICKNESS = 0.030
DIAGONAL_THICKNESS = 0.022


def half_width(z):
    """Half width of the tapering body at height *z*."""
    return BASE_HALF + (TOP_HALF - BASE_HALF) * z / HEIGHT


def _corners(z):
    w = half_width(z)
    return {
        "fl": (-w, +w),  # front-left  (+X is the front, +Y is the left side)
        "fr": (-w, -w),
        "bl": (+w, +w),
        "br": (+w, -w),
    }


def build():
    model = ModelBuilder("pylon")

    # --- four inclined legs ------------------------------------------------
    for sx, sy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        p1 = (sx * BASE_HALF, sy * BASE_HALF, 0.0)
        p2 = (sx * TOP_HALF, sy * TOP_HALF, HEIGHT)
        model.bar(p1, p2, LEG_THICKNESS, "steel")

    # --- four base plates --------------------------------------------------
    for sx, sy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        model.box((0.14, 0.14, 0.02), (sx * BASE_HALF, sy * BASE_HALF, 0.01), material="steel_dark")
        # stiffening gusset on top of every base plate
        model.box((0.07, 0.07, 0.03), (sx * BASE_HALF, sy * BASE_HALF, 0.035), material="steel_dark")

    # --- horizontal rings and X-bracing -----------------------------------
    levels = [0.375, 0.750, 1.125, HEIGHT]
    for z in levels:
        w = half_width(z)
        model.bar((-w, -w, z), (+w, -w, z), BRACE_THICKNESS, "steel")  # front
        model.bar((-w, +w, z), (+w, +w, z), BRACE_THICKNESS, "steel")  # back
        model.bar((-w, -w, z), (-w, +w, z), BRACE_THICKNESS, "steel")  # left
        model.bar((+w, -w, z), (+w, +w, z), BRACE_THICKNESS, "steel")  # right

    for z0, z1 in zip(levels[:-1], levels[1:]):
        w0, w1 = half_width(z0), half_width(z1)
        # front and back faces (normal +-Y)
        model.bar((-w0, -w0, z0), (+w1, -w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((+w0, -w0, z0), (-w1, -w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((-w0, +w0, z0), (+w1, +w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((+w0, +w0, z0), (-w1, +w1, z1), DIAGONAL_THICKNESS, "steel")
        # side faces (normal +-X)
        model.bar((-w0, -w0, z0), (-w1, +w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((-w0, +w0, z0), (-w1, -w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((+w0, -w0, z0), (+w1, +w1, z1), DIAGONAL_THICKNESS, "steel")
        model.bar((+w0, +w0, z0), (+w1, -w1, z1), DIAGONAL_THICKNESS, "steel")

    # --- two crossarm levels ---------------------------------------------
    for z in CROSSARM_Z:
        w = half_width(z)
        for side in (-1.0, 1.0):
            tip = (0.0, side * CROSSARM_HALF, z)
            root = (0.0, side * w, z)
            # console (horizontal cantilever)
            model.bar(root, tip, 0.055, "steel", width=0.045)
            # triangular strut from the body to the outer part of the console
            model.bar((0.0, side * w, z - 0.24), (0.0, side * 0.46, z - 0.02),
                      0.035, "steel", width=0.030)
            # connection plate where the console meets the body
            model.box((0.11, 0.018, 0.13), (0.0, side * (w + 0.012), z), material="steel_dark")
            # connection plate at the strut/console joint
            model.box((0.075, 0.075, 0.02), (0.0, side * 0.46, z - 0.015), material="steel_dark")
            # insulator hanger under the console tip
            model.box((0.07, 0.07, 0.02), (0.0, side * CROSSARM_HALF, z - 0.012),
                      material="steel_dark")

    # --- front plate: blue face + grey backing and edges ------------------
    plate_x = half_width(PLATE_Z) + PLATE_THICKNESS
    model.box((PLATE_THICKNESS, PLATE_SIZE, PLATE_SIZE),
              (plate_x, 0.0, PLATE_Z), material="blue_plate")
    model.box((0.006, PLATE_SIZE + 0.01, PLATE_SIZE + 0.01),
              (plate_x - 0.004, 0.0, PLATE_Z), material="steel_dark")
    # two brackets that attach the plate to the body
    for y in (-0.065, 0.065):
        model.box((0.03, 0.022, 0.03),
                  (half_width(PLATE_Z) + 0.004, y, PLATE_Z), material="steel_dark")

    return model
