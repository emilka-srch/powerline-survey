"""ArUco map generation: Gazebo marker model + aruco_map description.

The marker grid and ``map.txt`` are produced from one and the same list of
marker poses, so the identifiers, sizes and coordinates in the world and in
the navigation map can never drift apart.
"""

import os

MARKER_DICT_NAME = "DICT_4X4_250"
MARKER_LENGTH = 0.33          # side of the black square, metres
MARKER_BOX = 0.44             # side of the whole white tile, metres
MARKER_GRID = 1.0             # distance between marker centres, metres
MAP_HALF_EXTENT = 7.0         # map covers [-7, 7] x [-7, 7] metres
MARKER_HEIGHT = 0.003
MARKER_Z = 0.002             # centre height, keeps the tile above the ground plane
ROT_Z = 1.5707963267948966    # matches the stock clover marker models

HEADER = "# id\tlength\tx\ty\tz\trot_z\trot_y\trot_x\n"


def marker_layout(half_extent=MAP_HALF_EXTENT, spacing=MARKER_GRID):
    """Return [{'id', 'x', 'y'}, ...] ordered row by row from y = -half."""
    count = int(round(2 * half_extent / spacing)) + 1
    if count * count > 250:
        raise ValueError("DICT_4X4_250 has only 250 ids, grid is too large")
    markers = []
    for iy in range(count):
        y = -half_extent + iy * spacing
        for ix in range(count):
            x = -half_extent + ix * spacing
            markers.append({"id": iy * count + ix, "x": round(x, 6), "y": round(y, 6)})
    return markers


def _dictionary():
    import cv2
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    return cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_250)


def _marker_image(dictionary, marker_id, side_px):
    import cv2
    import numpy as np
    if hasattr(cv2.aruco, "generateImageMarker"):
        inner = cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    else:
        inner = cv2.aruco.drawMarker(dictionary, marker_id, side_px)
    border = int(round(side_px * (MARKER_BOX / MARKER_LENGTH - 1.0) / 2.0))
    total = side_px + 2 * border
    tile = np.full((total, total), 255, dtype=np.uint8)
    tile[border:border + side_px, border:border + side_px] = inner
    return tile


def write_map(model_dir, markers, texture_px=330, skip_textures=False):
    """Create the Gazebo model ``aruco_powerline`` and ``map.txt`` next to it."""
    textures = os.path.join(model_dir, "materials", "textures")
    scripts = os.path.join(model_dir, "materials", "scripts")
    os.makedirs(textures, exist_ok=True)
    os.makedirs(scripts, exist_ok=True)

    dictionary = None
    if not skip_textures:
        dictionary = _dictionary()

    material_chunks = []
    visuals = []
    for marker in markers:
        mid = marker["id"]
        name = "marker_{}".format(mid)
        if dictionary is not None:
            import cv2
            tile = _marker_image(dictionary, mid, texture_px)
            ok, encoded = cv2.imencode(".png", tile)
            if not ok:
                raise RuntimeError("failed to encode marker {}".format(mid))
            with open(os.path.join(textures, name + ".png"), "wb") as handle:
                handle.write(encoded.tobytes())

        material_chunks.append(
            "material aruco/{name}\n"
            "{{\n"
            "  technique\n"
            "  {{\n"
            "    pass\n"
            "    {{\n"
            "      ambient 0.9 0.9 0.9 1\n"
            "      diffuse 1 1 1 1\n"
            "      specular 0 0 0 1\n"
            "      texture_unit\n"
            "      {{\n"
            "        texture {name}.png\n"
            "        filtering none\n"
            "      }}\n"
            "    }}\n"
            "  }}\n"
            "}}\n".format(name=name)
        )

        visuals.append(
            '      <visual name="visual_{mid}">\n'
            '        <pose>{x} {y} {z} 0 0 {rot}</pose>\n'
            '        <cast_shadows>false</cast_shadows>\n'
            '        <geometry>\n'
            '          <box><size>{box} {box} {height}</size></box>\n'
            '        </geometry>\n'
            '        <material>\n'
            '          <script>\n'
            '            <uri>model://aruco_powerline/materials/scripts</uri>\n'
            '            <uri>model://aruco_powerline/materials/textures</uri>\n'
            '            <name>aruco/marker_{mid}</name>\n'
            '          </script>\n'
            '        </material>\n'
            '      </visual>'.format(
                mid=mid, x=_f(marker["x"]), y=_f(marker["y"]),
                z=_f(MARKER_Z), rot=_f(ROT_Z),
                box=_f(MARKER_BOX), height=_f(MARKER_HEIGHT),
            )
        )

    with open(os.path.join(scripts, "aruco_powerline.material"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(material_chunks))

    sdf = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<sdf version="1.6">\n'
        '  <model name="aruco_powerline">\n'
        '    <static>true</static>\n'
        '    <link name="link">\n'
        + "\n".join(visuals) + "\n"
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n'
    )
    with open(os.path.join(model_dir, "model.sdf"), "w", encoding="utf-8") as handle:
        handle.write(sdf)

    with open(os.path.join(model_dir, "model.config"), "w", encoding="utf-8") as handle:
        handle.write(
            '<?xml version="1.0"?>\n'
            '<model>\n'
            '  <name>aruco_powerline</name>\n'
            '  <version>1.0</version>\n'
            '  <sdf version="1.6">model.sdf</sdf>\n'
            '  <author><name>powerline-survey</name></author>\n'
            '  <description>Extended ArUco map covering the power line area</description>\n'
            '</model>\n'
        )

    return sdf


def map_txt(markers):
    lines = [HEADER]
    for marker in markers:
        lines.append("{id}\t{length}\t{x}\t{y}\t0\t0\t0\t0\n".format(
            id=marker["id"], length=MARKER_LENGTH,
            x=_f(marker["x"]), y=_f(marker["y"]),
        ))
    return "".join(lines)


def _f(value):
    text = "{:.6f}".format(value).rstrip("0").rstrip(".")
    return text if text not in ("", "-0") else "0"
