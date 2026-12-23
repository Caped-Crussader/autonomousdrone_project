#!/usr/bin/env python3
"""make_ground_photo.py — build the ground photo of the gec_goa world from QGroundControl's map cache.

Run it once per computer (needs PIL). It only reads the cache:
    python3 ros2_ws/src/kipa_sim/scripts/make_ground_photo.py [qgcMapCache.db]

Writes models/gec_goa_ground/ground.jpg: SIDE_M x SIDE_M metres, north up, centred on the GEC Goa home.
The imagery is Bing's, so the photo is git-ignored: do not commit it. If tiles are missing, download
the area in QGC (Application Settings > Maps, a satellite or hybrid Bing map, zoom up to 19).
"""
import io
import math
import sqlite3
import sys
from pathlib import Path

from PIL import Image

LAT, LON = 15.42734419, 73.9815321        # the world's origin, as in worlds/gec_goa.sdf.in
M_PER_DEG_N, M_PER_DEG_E = 110652, 107334  # WGS84 at this latitude, as Gazebo's GPS uses
SIDE_M = 1180                              # = the size of the ground visual in worlds/gec_goa.sdf.in
PIXELS = 4096                              # 0.29 m per pixel, the resolution of zoom 19
ZOOM = 19
OUT = Path(__file__).resolve().parents[1] / 'models' / 'gec_goa_ground' / 'ground.jpg'
CACHE = Path.home() / '.cache/QGroundControl/QGroundControl Daily/QGCMapCache/qgcMapCache.db'


def pixel(lat, lon):
    """Web Mercator pixel (x east, y south) at ZOOM."""
    n = 256 * 2 ** ZOOM
    return (lon + 180) / 360 * n, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n


def main():
    cache = Path(sys.argv[1]) if len(sys.argv) > 1 else CACHE
    if not cache.is_file():
        sys.exit(f'make_ground_photo.py: no QGroundControl map cache at {cache}')
    dlat, dlon = SIDE_M / 2 / M_PER_DEG_N, SIDE_M / 2 / M_PER_DEG_E
    left, top = pixel(LAT + dlat, LON - dlon)
    right, bottom = pixel(LAT - dlat, LON + dlon)
    x0, y0, x1, y1 = (int(v // 256) for v in (left, top, right, bottom))

    # QGC's key: map type (10 digits), x (8), y (8), zoom (3).
    db = sqlite3.connect(f'{cache.as_uri()}?mode=ro', uri=True)
    types = [t for (t,) in db.execute("SELECT DISTINCT type FROM Tiles WHERE format IN ('jpg', 'png')")]
    best = None
    for t in types:
        tiles = {}
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                row = db.execute('SELECT tile FROM Tiles WHERE hash = ?', (f'{t:010d}{x:08d}{y:08d}{ZOOM:03d}',)).fetchone()
                if row:
                    tiles[x, y] = row[0]
        if best is None or len(tiles) > len(best):
            best = tiles
    total = (x1 - x0 + 1) * (y1 - y0 + 1)
    missing = total - len(best or {})
    if missing:
        sys.exit(f'make_ground_photo.py: {missing} of {total} map tiles are not in the cache; see the top of this file')

    mosaic = Image.new('RGB', ((x1 - x0 + 1) * 256, (y1 - y0 + 1) * 256))
    for (x, y), data in best.items():
        mosaic.paste(Image.open(io.BytesIO(data)).convert('RGB'), ((x - x0) * 256, (y - y0) * 256))
    box = (left - x0 * 256, top - y0 * 256, right - x0 * 256, bottom - y0 * 256)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    mosaic.resize((PIXELS, PIXELS), Image.Resampling.LANCZOS, box=box).save(OUT, quality=88)
    print(f'{OUT}: {SIDE_M} x {SIDE_M} m, {total} tiles, {OUT.stat().st_size / 1e6:.1f} MB')


if __name__ == '__main__':
    main()
