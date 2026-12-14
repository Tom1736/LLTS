#!/usr/bin/env python3
"""Pack the rendered platform STLs into 3MF plates for Bambu Studio (or any slicer).

Each part becomes its own named object, already in print orientation and placed on a
256 x 256 mm plate (Bambu A1, P1, X1). Run build.ps1 or build.sh to regenerate.
"""
import os
import re
import struct
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, "stl")

# (output file, [(object name, stl file, [(x, y) centre on the 256x256 plate])])
PLATES = [
    ("platform_plate.3mf", [
        ("platform", "platform.stl", [(128, 128)]),
    ]),
    ("test_plate.3mf", [
        ("test_clips", "test_clips.stl", [(128, 70)]),
        ("test_footprints", "test_footprints.stl", [(128, 165)]),
    ]),
]


def read_stl(path):
    """Read ASCII or binary STL -> (vertices, triangles) with deduplicated vertices."""
    raw = open(path, "rb").read()
    is_ascii = raw.lstrip().startswith(b"solid") and b"facet normal" in raw[:1024]
    index, verts, tris = {}, [], []

    def add_tri(p0, p1, p2):
        tri = []
        for c in (p0, p1, p2):
            p = tuple(round(float(v), 5) for v in c)
            if p not in index:
                index[p] = len(verts)
                verts.append(p)
            tri.append(index[p])
        if len(set(tri)) == 3:
            tris.append(tri)

    if is_ascii:
        coords = re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", raw.decode("utf-8", errors="ignore"))
        for i in range(0, len(coords), 3):
            add_tri(coords[i], coords[i + 1], coords[i + 2])
    else:
        n = struct.unpack_from("<I", raw, 80)[0]
        off = 84
        for _ in range(n):
            vals = struct.unpack_from("<12fH", raw, off)
            off += 50
            add_tri(vals[3:6], vals[6:9], vals[9:12])
    return verts, tris


def mesh_volume_cm3(verts, tris):
    """Signed volume of a closed triangle mesh in cm^3."""
    vol = 0.0
    for a, b, c in tris:
        x0, y0, z0 = verts[a]
        x1, y1, z1 = verts[b]
        x2, y2, z2 = verts[c]
        vol += (x0 * (y1 * z2 - z1 * y2)
                - y0 * (x1 * z2 - z1 * x2)
                + z0 * (x1 * y2 - y1 * x2)) / 6.0
    return abs(vol) / 1000.0


def centred(verts):
    """Move the mesh so its footprint is centred on x = y = 0 and it sits on z = 0."""
    lo = [min(v[k] for v in verts) for k in range(3)]
    hi = [max(v[k] for v in verts) for k in range(3)]
    off = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]
    return [(v[0] - off[0], v[1] - off[1], v[2] - off[2]) for v in verts], [h - l for l, h in zip(lo, hi)]


def model_xml(parts):
    objs, items = [], []
    for oid, (name, stl, places) in enumerate(parts, start=1):
        verts, tris = read_stl(os.path.join(STL, stl))
        vol = mesh_volume_cm3(verts, tris)
        verts, size = centred(verts)
        v = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in verts)
        t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tris)
        objs.append(f'<object id="{oid}" name="{name}" type="model"><mesh><vertices>{v}</vertices>'
                    f'<triangles>{t}</triangles></mesh></object>')
        for x, y in places:
            items.append(f'<item objectid="{oid}" transform="1 0 0 0 1 0 0 0 1 {x} {y} 0"/>')
        print(f"  {name:16s} x{len(places)}  {size[0]:5.1f} x {size[1]:5.1f} x {size[2]:4.1f} mm   {vol:5.1f} cm^3")
    return ('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<model unit="millimeter" xml:lang="en-US" '
            'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
            '<metadata name="Title">LLTS electronics platform</metadata>'
            f'<resources>{"".join(objs)}</resources><build>{"".join(items)}</build></model>')


CONTENT_TYPES = ('<?xml version="1.0" encoding="UTF-8"?>\n'
                 '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                 '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                 '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                 '</Types>')
RELS = ('<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')

if __name__ == "__main__":
    for out, parts in PLATES:
        print(out)
        with zipfile.ZipFile(os.path.join(HERE, out), "w", zipfile.ZIP_DEFLATED) as z:
            z.writestr("[Content_Types].xml", CONTENT_TYPES)
            z.writestr("_rels/.rels", RELS)
            z.writestr("3D/3dmodel.model", model_xml(parts))
