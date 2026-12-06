"""Tiny SDF builder: static models assembled from parametric primitives.

Every model produced here has a single link with many <visual> elements and no
collisions.  That keeps the models cheap for Gazebo and avoids the "links
without joints" pitfall while still giving a fully volumetric, inspectable
structure.
"""

from . import geometry as g

MATERIALS = {
    "steel": {
        "ambient": (0.34, 0.34, 0.36),
        "diffuse": (0.55, 0.55, 0.58),
        "specular": (0.20, 0.20, 0.20),
        "emissive": (0.0, 0.0, 0.0),
    },
    "steel_dark": {
        "ambient": (0.16, 0.16, 0.17),
        "diffuse": (0.26, 0.26, 0.28),
        "specular": (0.15, 0.15, 0.15),
        "emissive": (0.0, 0.0, 0.0),
    },
    "blue_plate": {
        "ambient": (0.02, 0.10, 0.55),
        "diffuse": (0.05, 0.22, 0.90),
        "specular": (0.35, 0.35, 0.35),
        "emissive": (0.0, 0.04, 0.22),
    },
    "wire": {
        "ambient": (0.10, 0.10, 0.11),
        "diffuse": (0.18, 0.18, 0.19),
        "specular": (0.10, 0.10, 0.10),
        "emissive": (0.0, 0.0, 0.0),
    },
    "insulator_metal": {
        "ambient": (0.45, 0.45, 0.47),
        "diffuse": (0.62, 0.62, 0.64),
        "specular": (0.30, 0.30, 0.30),
        "emissive": (0.0, 0.0, 0.0),
    },
    "insulator_black": {
        "ambient": (0.015, 0.015, 0.015),
        "diffuse": (0.03, 0.03, 0.03),
        "specular": (0.20, 0.20, 0.20),
        "emissive": (0.0, 0.0, 0.0),
    },
    "insulator_brown": {
        "ambient": (0.24, 0.11, 0.04),
        "diffuse": (0.42, 0.21, 0.08),
        "specular": (0.25, 0.20, 0.15),
        "emissive": (0.02, 0.01, 0.0),
    },
    "insulator_red": {
        "ambient": (0.42, 0.02, 0.02),
        "diffuse": (0.78, 0.06, 0.06),
        "specular": (0.35, 0.10, 0.10),
        "emissive": (0.10, 0.0, 0.0),
    },
}


def material_xml(name):
    spec = MATERIALS[name]
    return (
        "        <material>\n"
        "          <ambient>{a}</ambient>\n"
        "          <diffuse>{d}</diffuse>\n"
        "          <specular>{s}</specular>\n"
        "          <emissive>{e}</emissive>\n"
        "        </material>"
    ).format(
        a=" ".join("{:.4f}".format(v) for v in spec["ambient"]),
        d=" ".join("{:.4f}".format(v) for v in spec["diffuse"]),
        s=" ".join("{:.4f}".format(v) for v in spec["specular"]),
        e=" ".join("{:.4f}".format(v) for v in spec["emissive"]),
    )


class ModelBuilder:
    """Collects primitives and renders a complete, static SDF model."""

    def __init__(self, name):
        self.name = name
        self.visuals = []

    # -- primitives ---------------------------------------------------------
    def box(self, size, xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), material="steel"):
        geometry = (
            "        <geometry>\n"
            "          <box><size>{sx} {sy} {sz}</size></box>\n"
            "        </geometry>"
        ).format(sx=g.fmt(size[0]), sy=g.fmt(size[1]), sz=g.fmt(size[2]))
        self._add(geometry, xyz, rpy, material)

    def bar(self, p1, p2, thickness, material="steel", width=None):
        """Box whose local +Z axis spans p1 -> p2."""
        delta = g.sub(p2, p1)
        length = g.norm(delta)
        if length < 1e-9:
            return
        width = thickness if width is None else width
        center = g.mul(g.add(p1, p2), 0.5)
        self.box((thickness, width, length), center, g.rpy_from_z(delta), material)

    def cylinder(self, radius, length, xyz=(0.0, 0.0, 0.0),
                 rpy=(0.0, 0.0, 0.0), material="steel"):
        geometry = (
            "        <geometry>\n"
            "          <cylinder><radius>{r}</radius><length>{l}</length></cylinder>\n"
            "        </geometry>"
        ).format(r=g.fmt(radius), l=g.fmt(length))
        self._add(geometry, xyz, rpy, material)

    void = None  # placeholder so editors do not treat the class as broken

    # -- output -------------------------------------------------------------
    def _add(self, geometry, xyz, rpy, material):
        self.visuals.append({
            "name": "visual_{:04d}".format(len(self.visuals) + 1),
            "geometry": geometry,
            "pose": "{} {} {} {} {} {}".format(
                g.fmt(xyz[0]), g.fmt(xyz[1]), g.fmt(xyz[2]),
                g.fmt(rpy[0]), g.fmt(rpy[1]), g.fmt(rpy[2]),
            ),
            "material": material_xml(material),
        })

    def render(self, declaration=True):
        parts = []
        if declaration:
            parts.append('<?xml version="1.0" encoding="UTF-8"?>')
        parts += [
            '<sdf version="1.6">',
            '  <model name="{}">'.format(self.name),
            '    <static>true</static>',
            '    <link name="link">',
        ]
        for visual in self.visuals:
            parts.extend([
                '      <visual name="{}">'.format(visual["name"]),
                '        <pose>{}</pose>'.format(visual["pose"]),
                '        <cast_shadows>true</cast_shadows>',
                visual["geometry"],
                visual["material"],
                '      </visual>',
            ])
        parts.extend([
            '    </link>',
            '  </model>',
            '</sdf>',
            '',
        ])
        return "\n".join(parts)


def model_config(name, sdf_file="model.sdf", description=""):
    return (
        '<?xml version="1.0"?>\n'
        '<model>\n'
        '  <name>{name}</name>\n'
        '  <version>1.0</version>\n'
        '  <sdf version="1.6">{sdf}</sdf>\n'
        '  <author><name>powerline-survey</name></author>\n'
        '  <description>{desc}</description>\n'
        '</model>\n'
    ).format(name=name, sdf=sdf_file, desc=description)
