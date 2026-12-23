#!/usr/bin/env python3
"""Static checks on the Gazebo assets (plan Task 8). Run by ctest; stdlib only.

1. The pad model's beacon markers sit at p_link = R_padlink_M * p_M for every beacon in
   config/beacons.yaml (the same R_padlink_M as kipa_sim::R_padlink_M()).
2. The board is 0.75 x 0.75 m (measured from a photo of the real one) with its top face at
   the link origin, for the collision box and for the mesh you see. Meshes and textures exist.
   The cables are under the board. The four wheels stand on the ground when the pad is at start_world.sh's default PAD_POSE.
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
    check(size == [0.75, 0.75, 0.02], f"collision size {size}")
    check(abs(pose[2] + size[2] / 2) < 1e-9, f"collision top face not at link origin: pose z {pose[2]}")

    check(len(link.findall("./collision")) == 1, "only the board may collide (wheels, box and cables are visual)")

    # Every file the model refers to exists; the board mesh is as large as the collision box.
    files = [e.text for tag in ("uri", "albedo_map") for e in link.iter(tag)]
    check(len(files) >= 3, f"expected meshes and a texture, got {files}")
    for f in files:
        check(f.startswith("model://kipa_pad/"), f"{f}: use a model:// path, so that Gazebo's GUI finds it too")
        check((PKG / "models" / f.removeprefix("model://")).is_file(), f"missing file {f}")
    board = PKG / "models" / "kipa_pad" / "meshes" / "board.obj"
    if board.is_file():
        verts = [[float(v) for v in ln.split()[1:4]] for ln in board.read_text().splitlines() if ln.startswith("v ")]
        lo, hi = [min(c) for c in zip(*verts)], [max(c) for c in zip(*verts)]
        check(all(abs(a - b) < 1e-6 for a, b in zip(lo + hi, [-0.375, -0.375, -0.02, 0.375, 0.375, 0.0])),
              f"board mesh spans {lo} .. {hi}")

    # The cables run under the board: nothing but the LED modules and the controller box is on top.
    cables = PKG / "models" / "kipa_pad" / "meshes" / "cables.obj"
    if cables.is_file():
        top = max(float(ln.split()[3]) for ln in cables.read_text().splitlines() if ln.startswith("v "))
        check(top <= -0.02 + 1e-6, f"cables reach z = {top:+.4f} m, but the underside of the board is at -0.02 m")

    # Wheels: cylinders lying on their side; their lowest point is the ground.
    pad_z = float(re.search(r'PAD_POSE="\$\{ARGS\[1\]:-([^}]*)\}"', (PKG / "scripts" / "start_world.sh").read_text())
                  .group(1).split()[2])
    wheels = [v for v in link.findall("./visual") if v.get("name").startswith("wheel_")]
    check(len(wheels) == 4, f"expected 4 wheels, got {len(wheels)}")
    for v in wheels:
        z = float(v.findtext("pose").split()[2]) - float(v.findtext("./geometry/cylinder/radius"))
        check(abs(z + pad_z) < 1e-6, f"{v.get('name')}: lowest point {z:+.3f} m, but the ground is at {-pad_z:+.3f} m")

world_txt = (PKG / "worlds" / "kipa_landing.sdf.in").read_text()
check("@PAD_POSE@" in world_txt and "@DRONE_POSE@" in world_txt, "pose placeholders missing")
world = ET.fromstring(world_txt.replace("@PAD_POSE@", "0 0 0.15 0 0 0").replace("@DRONE_POSE@", "6 4 0.24 0 0 0"))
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

# gec_goa: kipa_landing with other looks. Everything that affects the flight must stay the same.
def physics_only(text):
    root = ET.fromstring(re.sub(r"@\w+@", "0 0 0 0 0 0", text))
    for parent in list(root.iter()):
        for child in list(parent):
            if child.tag in ("scene", "visual"):
                parent.remove(child)
    root.find("./world").set("name", "")
    return ET.canonicalize(ET.tostring(root, encoding="unicode"), strip_text=True)


goa_txt = (PKG / "worlds" / "gec_goa.sdf.in").read_text()
check(physics_only(goa_txt) == physics_only(world_txt), "gec_goa differs from kipa_landing in more than its looks")
check(ET.fromstring(re.sub(r"@\w+@", "0 0 0 0 0 0", goa_txt)).find("./world").get("name") == "gec_goa",
      "the world in gec_goa.sdf.in must be named gec_goa")
photo = (PKG / "scripts" / "make_ground_photo.py").read_text()
side = re.search(r"^SIDE_M = (\d+)", photo, re.M).group(1)
check(f"<size>{side} {side}</size>" in goa_txt, f"gec_goa's photo must be {side} x {side} m, as make_ground_photo.py builds it")
origin = re.search(r"^LAT, LON = ([\d.]+), ([\d.]+)", photo, re.M).groups()
check(origin == (w.findtext("./spherical_coordinates/latitude_deg"), w.findtext("./spherical_coordinates/longitude_deg")),
      "make_ground_photo.py is not centred on the world's origin")

if failures:
    print("FAIL:\n  " + "\n  ".join(failures))
    sys.exit(1)
print(f"OK: {len(beacons)} beacons, pad geometry, world template")
