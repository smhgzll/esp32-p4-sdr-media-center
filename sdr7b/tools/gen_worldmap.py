#!/usr/bin/env python3
"""Build main/worldmap.bin, the world map of the radio map page, from Natural Earth GeoJSON (public domain).

    python3 tools/gen_worldmap.py ne_110m_land.geojson ne_50m_land.geojson \
        ne_50m_admin_0_boundary_lines_land.geojson main/worldmap.bin

The GeoJSON files are in https://github.com/nvkelso/natural-earth-vector (geojson/). Coordinates are projected to
Web Mercator (latitude clipped to +-85.0511), scaled to 0..65535 on both axes and simplified (Douglas-Peucker in
projected units).

File format, little endian:
    "WMAP", u16 version (1), u16 layer count
    per layer: u8 kind (0 = filled rings, 1 = lines), u8 first zoom, u8 last zoom, u8 0,
               u32 rings, u32 points, u32 ring table offset, u32 point offset
    ring table: u32 first point, u32 points, u16 x0, y0, x1, y1 (bounding box)
    points: u16 x, u16 y
"""
import json
import math
import struct
import sys

LAT_MAX = 85.0511


def project(lon, lat):
    lat = max(-LAT_MAX, min(LAT_MAX, lat))
    x = (lon + 180.0) / 360.0
    y = 0.5 - math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)) / (2 * math.pi)
    return (min(65535, max(0, round(x * 65535))), min(65535, max(0, round(y * 65535))))


def simplify(pts, tol):
    """Douglas-Peucker, iterative."""
    if len(pts) < 3:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = pts[a]
        bx, by = pts[b]
        dx, dy = bx - ax, by - ay
        n = math.hypot(dx, dy)
        best, bi = -1.0, -1
        for i in range(a + 1, b):
            px, py = pts[i]
            d = abs(dy * (px - ax) - dx * (py - ay)) / n if n else math.hypot(px - ax, py - ay)
            if d > best:
                best, bi = d, i
        if bi >= 0 and best > tol:
            keep[bi] = True
            stack.append((a, bi))
            stack.append((bi, b))
    return [p for p, k in zip(pts, keep) if k]


def rings_of(path, lines):
    with open(path) as f:
        d = json.load(f)
    out = []
    for ft in d["features"]:
        g = ft["geometry"]
        if g is None:
            continue
        t, c = g["type"], g["coordinates"]
        if t == "Polygon":
            parts = c
        elif t == "MultiPolygon":
            parts = [r for p in c for r in p]
        elif t == "LineString":
            parts = [c]
        elif t == "MultiLineString":
            parts = c
        else:
            continue
        for r in parts:
            out.append([project(p[0], p[1]) for p in r])
    return out


def layer(path, kind, z0, z1, tol):
    rings = []
    for r in rings_of(path, kind == 1):
        q = []
        for p in r:
            if not q or q[-1] != p:
                q.append(p)
        if kind == 0 and len(q) > 1 and q[0] == q[-1]:
            q.pop()  # the fill closes rings itself
        if kind == 0 and len(q) > 3:
            # simplify a closed ring as two open halves so its ends stay put
            h = len(q) // 2
            q = simplify(q[:h + 1], tol)[:-1] + simplify(q[h:] + [q[0]], tol)[:-1]
        elif kind == 1:
            q = simplify(q, tol)
        if len(q) >= (3 if kind == 0 else 2):
            rings.append(q)
    return kind, z0, z1, rings


def main():
    if len(sys.argv) != 5:
        print(__doc__)
        return 2
    land110, land50, borders50, out = sys.argv[1:]
    layers = [
        layer(land110, 0, 0, 1, 6.0),
        layer(land50, 0, 2, 255, 1.5),
        layer(borders50, 1, 1, 255, 2.0),
    ]
    head = struct.pack("<4sHH", b"WMAP", 1, len(layers))
    off = len(head) + 20 * len(layers)
    lh, body = b"", b""
    for kind, z0, z1, rings in layers:
        npts = sum(len(r) for r in rings)
        ring_off = off + len(body)
        pt_off = ring_off + 16 * len(rings)
        lh += struct.pack("<BBBBIIII", kind, z0, z1, 0, len(rings), npts, ring_off, pt_off)
        tab, pts, first = b"", b"", 0
        for r in rings:
            xs = [p[0] for p in r]
            ys = [p[1] for p in r]
            tab += struct.pack("<IIHHHH", first, len(r), min(xs), min(ys), max(xs), max(ys))
            pts += b"".join(struct.pack("<HH", *p) for p in r)
            first += len(r)
        body += tab + pts
        print(f"layer kind {kind} zoom {z0}-{z1}: {len(rings)} rings, {npts} points")
    with open(out, "wb") as f:
        f.write(head + lh + body)
    print(f"{out}: {len(head) + len(lh) + len(body)} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
