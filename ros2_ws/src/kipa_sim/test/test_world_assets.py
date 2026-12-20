#!/usr/bin/env python3
"""Static checks on the Gazebo assets (plan Task 8). Run by ctest; stdlib only.

1. The pad model's beacon markers sit at p_link = R_padlink_M * p_M for every beacon in
   config/beacons.yaml (the same R_padlink_M as kipa_sim::R_padlink_M()).
2. pad_link's collision box is 1 x 1 x 0.04 with its top face at the link origin.
3. The world template declares no world-level <plugin> (otherwise PX4's server.config
   systems are not loaded), keeps the x500 odometry publisher at 250 Hz, and has both
   @PAD_POSE@ and @DRONE_POSE@ placeholders.
"""
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

PKG = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]
R_PADLINK_M = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
failures = []


def check(cond, msg):
    if not cond:
        failures.append(msg)


def load_beacons(path):
    out = {}
    pat = re.compile(r"\{id:\s*(\d+),\s*x:\s*([-\d.]+),\s*y:\s*([-\d.]+),\s*z:\s*([-\d.]+)")
    for line in path.read_text().splitlines():
        m = pat.search(line)
        if m:
            out[int(m.group(1))] = tuple(float(v) for v in m.groups()[1:])
    return out


beacons = load_beacons(PKG / "config" / "beacons.yaml")
check(len(beacons) == 7, f"expected 7 beacons in beacons.yaml, got {len(beacons)}")

model = ET.parse(PKG / "models" / "kipa_pad" / "model.sdf").getroot()
link = model.find("./model/link[@name='pad_link']")
check(link is not None, "pad_link not found")
if link is not None:
    for bid, p_m in beacons.items():
        vis = link.find(f"./visual[@name='beacon_{bid}']")
        check(vis is not None, f"no visual for beacon {bid}")
        if vis is None:
            continue
        x, y, z = (float(v) for v in vis.find("pose").text.split()[:3])
        exp = [sum(R_PADLINK_M[r][c] * p_m[c] for c in range(3)) for r in range(3)]
        # marker centre is 0.0025 m above the beacon point (cylinder length 0.005)
        got = (x, y, z - 0.0025)
        check(all(abs(g - e) < 1e-5 for g, e in zip(got, exp)),
              f"beacon {bid}: marker {got} != R_padlink_M * p_M {tuple(round(e, 6) for e in exp)}")
    col = link.find("./collision")
    size = [float(v) for v in col.find("./geometry/box/size").text.split()]
    pose = [float(v) for v in col.find("pose").text.split()]
    check(size == [1.0, 1.0, 0.04], f"collision size {size}")
    check(abs(pose[2] + size[2] / 2) < 1e-9, f"collision top face not at link origin: pose z {pose[2]}")

world_txt = (PKG / "worlds" / "kipa_landing.sdf.in").read_text()
check("@PAD_POSE@" in world_txt and "@DRONE_POSE@" in world_txt, "pose placeholders missing")
world = ET.fromstring(world_txt.replace("@PAD_POSE@", "0 0 0.04 0 0 0").replace("@DRONE_POSE@", "6 4 0.24 0 0 0"))
w = world.find("./world")
check(w is not None and w.get("name") == "kipa_landing", "world must be named kipa_landing")
if w is not None:
    check(not w.findall("./plugin"), "world-level <plugin> found: PX4 server.config would not load")
    x500 = [i for i in w.findall("./include") if i.findtext("name") == "x500_0"]
    check(len(x500) == 1, "exactly one x500_0 include expected")
    if x500:
        odom = x500[0].find("./plugin[@name='gz::sim::systems::OdometryPublisher']")
        check(odom is not None and odom.findtext("odom_publish_frequency") == "250",
              "x500_0 needs the 250 Hz OdometryPublisher")
    pad = [i for i in w.findall("./include") if i.findtext("name") == "landing_pad"]
    check(len(pad) == 1 and pad[0].findtext("uri") == "model://kipa_pad", "landing_pad include missing")

if failures:
    print("FAIL:\n  " + "\n  ".join(failures))
    sys.exit(1)
print(f"OK: {len(beacons)} beacons, pad geometry, world template")
