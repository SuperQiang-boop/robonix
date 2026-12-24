# SPDX-License-Identifier: MulanPSL-2.0
"""Edit the saved localization grid without changing the live session."""
import base64
from contextlib import closing
import hashlib
import io
from pathlib import Path
import sqlite3
import struct
import tempfile
import time
import zlib

from mapping_rbnx import map_ops


def _grid(path):
    from PIL import Image

    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)) as db:
        row = db.execute(
            "SELECT opt_map, opt_map_x_min, opt_map_y_min, opt_map_resolution FROM Admin"
        ).fetchone()
    if not row or not row[0]:
        raise ValueError("No saved RTAB-Map localization grid")
    blob, x, y, resolution = row
    # RTAB-Map appends rows, columns and OpenCV type to the zlib stream.
    height, width, kind = struct.unpack("<iii", blob[-12:])
    if kind != 1 or min(width, height) <= 0 or width * height > Image.MAX_IMAGE_PIXELS:
        raise ValueError("Unsupported RTAB-Map grid")
    decoder = zlib.decompressobj()
    data = decoder.decompress(blob[:-12], width * height + 1)
    if not decoder.eof or len(data) != width * height or set(data) - {0, 100, 255}:
        raise ValueError("Expected a trinary occupancy grid")
    grid = Image.frombytes("L", (width, height), data, "raw", "L", 0, -1)
    revision = hashlib.sha256(blob + struct.pack("<ddd", x, y, resolution)).hexdigest()
    return grid, revision, dict(origin=[x, y, 0.0], resolution=resolution)


def _preview(grid):
    return grid.point([254] + [0] * 254 + [205])


def edit_map(root, body):
    from PIL import Image, ImageDraw
    import yaml

    root = Path(root).resolve()
    mid = body.get("map_id", "")
    if not mid or mid.startswith(".") or map_ops._sanitize_map_id(mid) != mid:
        raise ValueError("Invalid map ID")
    source = root / mid
    if source.is_symlink() or (source / "rtabmap.db").is_symlink():
        raise ValueError("Cannot edit linked maps")
    database = source / "rtabmap.db"
    grid, revision, geometry = _grid(database)
    if "target" not in body:
        png = io.BytesIO()
        _preview(grid).save(png, "PNG")
        return dict(ok=True, revision=revision, png=base64.b64encode(png.getvalue()).decode())

    target = body["target"]
    if not target or target.startswith(".") or map_ops._sanitize_map_id(target) != target:
        raise ValueError("Choose a new map ID using letters, digits, dots, - or _")
    if (root / target).exists():
        raise ValueError("Map ID already exists")
    if body.get("revision") != revision:
        raise ValueError("Map changed. Reopen the editor.")
    polygons = body.get("polygons", [body.get("points", [])])
    if not isinstance(polygons, list) or not polygons:
        raise ValueError("Select an area")
    mask = Image.new("L", grid.size)
    draw = ImageDraw.Draw(mask)
    for points in polygons:
        if not 3 <= len(points) <= 512:
            raise ValueError("Select 3–512 vertices")
        vertices = []
        for x, y in points:
            if type(x) is not int or type(y) is not int or not (
                0 <= x < grid.width and 0 <= y < grid.height
            ):
                raise ValueError("Invalid grid coordinates")
            vertices.append((x, y))
        area = sum(x * v - y * u for (x, y), (u, v) in zip(vertices, vertices[1:] + vertices[:1]))
        if not area:
            raise ValueError("Select a non-empty polygon")
        draw.polygon(vertices, fill=255)
    count = grid.histogram(mask)[100]
    if not count:
        raise ValueError("No obstacles selected")
    grid.paste(grid.point(lambda n: 0 if n == 100 else n), mask=mask)
    blob = zlib.compress(grid.tobytes("raw", "L", 0, -1))
    blob += struct.pack("<iii", grid.height, grid.width, 1)

    with tempfile.TemporaryDirectory(dir=root, prefix=".edit-") as tmp:
        stage = Path(tmp)
        copy = stage / "rtabmap.db"
        ok, detail = map_ops._sqlite_backup(str(database), str(copy))
        if not ok:
            raise ValueError(detail)
        if _grid(copy)[1] != revision:
            raise ValueError("Map changed. Reopen the editor.")
        with closing(sqlite3.connect(copy)) as db, db:
            db.execute("UPDATE Admin SET opt_map=?", (blob,))
        image = _preview(grid)
        image.save(stage / "occupancy.png")
        image.save(stage / "occupancy.pgm", "PPM")
        config = dict(image="occupancy.pgm", negate=0, occupied_thresh=0.65,
                      free_thresh=0.25, **geometry)
        (stage / "occupancy.yaml").write_text(yaml.safe_dump(config, default_flow_style=None))
        meta = dict(map_id=target, saved_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                     spatial_artifact="rtabmap.db", frame_id="map",
                    width=grid.width, height=grid.height, cloud_points=0, **geometry)
        (stage / "meta.yaml").write_text(yaml.safe_dump(meta, default_flow_style=None))
        stage.rename(root / target)
    return dict(ok=True, detail=f"Cleared {count} cells. Load {target} to apply.")
