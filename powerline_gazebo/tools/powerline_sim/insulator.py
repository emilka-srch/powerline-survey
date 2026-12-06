"""Suspended insulator model (изолятор).

Origin is the top attachment point, the insulator hangs down along -Z.
Overall length is 0.15 m, the largest shed diameter is 0.10 m.
Three colour variants are produced: black / brown / red.
"""

from .sdf import ModelBuilder

LENGTH = 0.15
MAX_DIAMETER = 0.10

COLORS = {
    "black": "insulator_black",
    "brown": "insulator_brown",
    "red": "insulator_red",
}

# colour -> (state, human readable Russian state)
STATES = {
    "black": "ok",
    "brown": "wear",
    "red": "defect",
}


def build(color):
    if color not in COLORS:
        raise ValueError("unknown insulator colour: {}".format(color))
    material = COLORS[color]
    model = ModelBuilder("insulator_{}".format(color))

    # central rod, from the hanger down to the bottom fitting
    model.cylinder(0.018, LENGTH, (0.0, 0.0, -LENGTH / 2.0), material=material)
    # top hanger
    model.cylinder(0.020, 0.020, (0.0, 0.0, -0.010), material="insulator_metal")
    # three sheds (юбки), largest diameter 0.10 m
    for z in (-0.035, -0.090, -0.140):
        model.cylinder(MAX_DIAMETER / 2.0, 0.020, (0.0, 0.0, z), material=material)
        model.cylinder(0.030, 0.008, (0.0, 0.0, z + 0.014), material=material)
    # bottom pin
    model.cylinder(0.010, 0.014, (0.0, 0.0, -LENGTH + 0.007), material="insulator_metal")

    return model


def models():
    return {color: build(color) for color in COLORS}
