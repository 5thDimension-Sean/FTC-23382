"""Build Limelight maps from the BIOBUZZ STEP and FIRST manual figures 9-10, 9-15 and 9-17."""
from itertools import product
import json
from math import cos, radians, dist
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "fmaps"
C = cos(radians(30))
# STEP sticker outer faces at reference holes, inches from field center and tile surface.
# Move 2.75 inches along the sticker from the notched edge to the printed centerline.
ROWS = {True: (10.7249 + 2.75*C, 48.4118 + 2.75*.5),
        False: (9.2267 + 2.75*C, 36.8927 - 2.75*.5)}
SIDES = ("Audience", "Scoring")


def build(red, blue):
    tags = []
    for first, lateral, side, raised in (
        (30, -12.75, "Scoring", red), (34, -12.75, "Audience", red),
        (38, 12.75, "Audience", blue), (42, 12.75, "Scoring", blue)
    ):
        # LL X points to audience, Y to blue, Z up. Pedro = (72+Y, 72-X) in inches.
        sign = 1 if side == "Audience" else -1
        up = side == raised
        depth, height = ROWS[up]
        tilt = .5 if up else -.5
        for i, offset in enumerate((-6.5, -2.75, 2.75, 6.5)):
            # Columns are outward normal, tag horizontal axis, tag top, translation (m).
            matrix = [sign*tilt, 0, sign*C, sign*depth*.0254,
                      0, sign, 0, (lateral + sign*offset)*.0254,
                      -C, 0, tilt, height*.0254,
                      0, 0, 0, 1]
            tags.append(dict(family="apriltag3_36h11_classic", id=first+i, size=82.55,
                             transform=[round(v, 10) for v in matrix], unique=1))
    return {"fiducials": tags}


def check(data):
    tags = data["fiducials"]
    assert [t["id"] for t in tags] == list(range(30, 46))
    for t in tags:
        m = t["transform"]
        assert len(m) == 16 and m[12:] == [0, 0, 0, 1]
        assert abs(m[5]*(m[0]*m[10]-m[2]*m[8])-1) < 1e-8
        assert abs(m[0]*m[2]+m[8]*m[10]) < 1e-8
    for i in (0, 8):
        assert sum(t["transform"][11] > 1.2 for t in tags[i:i+8]) == 4
    for i in range(0, 16, 4):
        row = [t["transform"][3:12:4] for t in tags[i:i+4]]
        for a, b, spacing in zip(row, row[1:], (3.75, 5.5, 3.75)):
            assert abs(dist(a, b)/.0254 - spacing) < 1e-6


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for red, blue in product(SIDES, repeat=2):
        path = OUT / f"BioBuzz-Red{red}Up-Blue{blue}Up.fmap"
        data = build(red, blue)
        check(data)
        path.write_text(json.dumps(data, indent=2) + "\n", encoding="ascii")
        check(json.loads(path.read_text()))
        print(path.name, "validated")
