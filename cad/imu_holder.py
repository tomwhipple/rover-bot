"""IMU holder: one printed part that holds the GY-BNO085 breakout flat on the rover's top deck,
square to the body, screwed through the slot along the deck's rear edge (#43).

    python cad/imu_holder.py            # build/cad/imu_holder.{stl,step}, imu_holder_assembly.step
    python cad/imu_holder.py --render   # also docs/img/imu-holder*.png (needs mujoco)

Needs build123d. Frame = the rover's and the print's: x forward, y left, z up; z = 0 is the
underside, which lies on the deck (and on the bed); the origin is the board's centre. Dimensions
are in mm; sources are in docs/imu-holder.md.
"""
import argparse
import os
import sys

from build123d import (Axis, Box, Color, Compound, Cylinder, Polygon, Pos, export_step,
                       export_stl, extrude, fillet)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# GY-BNO08X breakout (Teyleten, Amazon B0CL26J81F). Outline and holes from the biped repo's
# perspective-corrected photo (2026-07-27), not calipers: MEASURE before printing.
PCB_X, PCB_Y, PCB_T = 15.5, 25.4, 0.8       # x across the pad row, y along it
PAD_PITCH, PADS = 2.54, 10
PAD_INSET = 1.27                            # pad / header-hole centre from the pad edge
HOLE_FROM_PAD_EDGE = 12.9
HOLE_DY = 20.8

# Board to holder: M2 self-tapping screws, as on the camera riser.
PILOT_D = 1.8
BOSS_D = 5.0

# Holder to deck: two M3 screws side by side through the slot along the deck's rear edge, nuts
# underneath. The slot (Tom, calipers, 2026-12-04): 3.24 wide, 31.19 long over its rounded ends,
# so screw centres can sit up to 31.19 - 3.24 = 27.95 apart; MOUNT_DY leaves ~1 mm at each end.
SLOT_W, SLOT_L = 3.24, 31.19
MOUNT_DY = 26.0
MOUNT_CLEAR_D = 3.4
M3_HEAD_D = 5.6
MOUNT_FROM_WALL = 5.0
assert MOUNT_DY <= SLOT_L - SLOT_W - 1.0, "the screws do not fit the deck's slot"        # hole centre behind the pocket's rear wall
MOUNT_TO_EDGE = 4.5          # hole centre to the plate's rear edge

PLATE_T = 2.4
SEAT_H = 2.0                 # board underside above the plate: clears the underside parts
CLEAR = 0.35                 # pocket clearance per side; FDM walls come in ~0.2 proud
WALL_T = 1.6
WALL_PROUD = 1.0             # wall top above the board's top face
LEDGE_W = 1.2                # support under each short edge
PAD_ZONE = 3.5               # from the pad edge: no support there (solder joints, header tails)
PLATE_HALF_Y = 17.5
PLATE_R = 3.0
ARROW_H = 0.6                # raised, so it reads on the print
DECK_R = 100.0               # robo/robot.json body_radius_m; the deck mock only

# The board's pad edge faces forward (+x): the wires run forward, to the Pi.
PAD_EDGE_X = PCB_X / 2
SEAT_Z = PLATE_T + SEAT_H
HOLES = tuple((PAD_EDGE_X - HOLE_FROM_PAD_EDGE, sy * HOLE_DY / 2) for sy in (-1, 1))
POCKET_X = (-PCB_X / 2 - CLEAR, PCB_X / 2 + CLEAR)
POCKET_HY = PCB_Y / 2 + CLEAR
WALL_TOP = SEAT_Z + PCB_T + WALL_PROUD
REAR_WALL_X = POCKET_X[0] - WALL_T
MOUNT_X = REAR_WALL_X - MOUNT_FROM_WALL
MOUNTS = tuple((MOUNT_X, sy * MOUNT_DY / 2) for sy in (-1, 1))
SLOT_X = (PAD_EDGE_X - PAD_ZONE + 0.3, PAD_EDGE_X + 0.9)
PLATE_X = (MOUNT_X - MOUNT_TO_EDGE, SLOT_X[1] + 2.5)


def box(x0, x1, y0, y1, z0, z1):
    x0, x1, y0, y1 = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def holder():
    plate = box(PLATE_X[0], PLATE_X[1], -PLATE_HALF_Y, PLATE_HALF_Y, 0, PLATE_T)
    part = fillet(plate.edges().filter_by(Axis.Z), PLATE_R)
    part += box(REAR_WALL_X, POCKET_X[0], -POCKET_HY - WALL_T, POCKET_HY + WALL_T, PLATE_T,
                WALL_TOP)
    for sy in (-1, 1):
        part += box(REAR_WALL_X, POCKET_X[1], sy * POCKET_HY, sy * (POCKET_HY + WALL_T), PLATE_T,
                    WALL_TOP)
        part += box(POCKET_X[0], PAD_EDGE_X - PAD_ZONE, sy * (PCB_Y / 2 - LEDGE_W), sy * POCKET_HY,
                    PLATE_T, SEAT_Z)
    for x, y in HOLES:
        part += Pos(x, y, (PLATE_T + SEAT_Z) / 2) * Cylinder(BOSS_D / 2, SEAT_H)
    for x, y in HOLES:
        part -= Pos(x, y, SEAT_Z / 2) * Cylinder(PILOT_D / 2, SEAT_Z + 1)
    for x, y in MOUNTS:
        part -= Pos(x, y, PLATE_T / 2) * Cylinder(MOUNT_CLEAR_D / 2, PLATE_T + 1)
    # Header tails and solder joints under the pad row drop into a slot through the plate.
    part -= box(SLOT_X[0], SLOT_X[1], -PCB_Y / 2 + 0.1, PCB_Y / 2 - 0.1, -1, PLATE_T + 1)
    # Forward arrow between the mounting screws.
    ax0, ax1, head = PLATE_X[0] + 1.5, REAR_WALL_X - 1.2, 3.5
    tip = ((ax1, 0), (ax1 - head, 3.5), (ax1 - head, 1.1), (ax0, 1.1), (ax0, -1.1),
           (ax1 - head, -1.1), (ax1 - head, -3.5))
    part += Pos(0, 0, PLATE_T) * extrude(Polygon(*tip, align=None), amount=ARROW_H)
    return part


def mocks():
    """Board, header, screws and the deck, for the renders and the CAD view. The deck is a disc
    with the measured slot on the screw line; how far that slot is from the deck's edge was not
    measured (8 mm here).
    The chip's place on the board is from the photo; nothing in the holder depends on it."""
    z = SEAT_Z
    deck_cx = MOUNT_X + DECK_R - 8.0
    hx = PAD_EDGE_X - PAD_INSET
    deck = Pos(deck_cx, 0, -1.5) * Cylinder(DECK_R, 3.0)
    deck -= box(MOUNT_X - SLOT_W / 2, MOUNT_X + SLOT_W / 2, -(SLOT_L - SLOT_W) / 2,
                (SLOT_L - SLOT_W) / 2, -4, 1)
    for sy in (-1, 1):
        deck -= Pos(MOUNT_X, sy * (SLOT_L - SLOT_W) / 2, -1.5) * Cylinder(SLOT_W / 2, 5)
    parts = [("deck", deck, (0.8, 0.82, 0.88)),
             ("gy_bno085", box(-PCB_X / 2, PCB_X / 2, -PCB_Y / 2, PCB_Y / 2, z, z + PCB_T),
              (0.4, 0.2, 0.65)),
             ("bno085_chip", box(-4.2, 1.0, -2.6, 2.6, z + PCB_T, z + PCB_T + 1.1),
              (0.08, 0.08, 0.08)),
             ("header", box(hx - 1.27, hx + 1.27, -PCB_Y / 2, PCB_Y / 2, z + PCB_T, z + PCB_T + 2.5),
              (0.12, 0.12, 0.12))]
    for i in range(PADS):
        y = (i - (PADS - 1) / 2) * PAD_PITCH
        parts.append((f"pin{i}", Pos(hx, y, z + PCB_T + 2.5) * Box(0.64, 0.64, 12.0),
                      (0.85, 0.7, 0.2)))
    for i, (x, y) in enumerate(HOLES):
        parts.append((f"m2_screw{i}", Pos(x, y, z + PCB_T + 0.7) * Cylinder(1.9, 1.4),
                      (0.6, 0.6, 0.62)))
    for i, (x, y) in enumerate(MOUNTS):
        parts.append((f"m3_screw{i}", Pos(x, y, PLATE_T + 1.0) * Cylinder(M3_HEAD_D / 2, 2.0),
                      (0.6, 0.6, 0.62)))
    return parts


def export_assembly(part, path):
    children = []
    for name, shape, rgb in [("imu_holder", part, (0.95, 0.5, 0.1))] + mocks():
        shape.label, shape.color = name, Color(*rgb)
        children.append(shape)
    export_step(Compound(label="imu_holder_assembly", children=children), path)


def render(stl_path, out_dir):
    if sys.platform == "darwin":
        os.environ.setdefault("MUJOCO_GL", "cgl")
    import mujoco
    from PIL import Image

    mesh_dir = os.path.dirname(stl_path)
    assets = [f'<mesh name="imu_holder" file="{os.path.basename(stl_path)}" scale="0.001 0.001 0.001"/>']
    holder_geom = '<geom type="mesh" mesh="imu_holder" rgba="0.95 0.5 0.1 1"/>'
    mock_geoms = []
    for name, shape, rgb in mocks():
        export_stl(shape, os.path.join(mesh_dir, f"mock_{name}.stl"))
        assets.append(f'<mesh name="{name}" file="mock_{name}.stl" scale="0.001 0.001 0.001"/>')
        mock_geoms.append(f'<geom type="mesh" mesh="{name}" rgba="{rgb[0]} {rgb[1]} {rgb[2]} 1"/>')

    def scene(geoms, cam_pos, target):
        return f"""<mujoco>
  <compiler meshdir="{mesh_dir}"/>
  <visual><global offwidth="1400" offheight="1100"/><quality shadowsize="4096"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1"/></visual>
  <asset>{''.join(assets)}</asset>
  <worldbody>
    <light pos="0.2 -0.3 0.4" dir="-0.4 0.6 -0.7" diffuse="0.5 0.5 0.5" castshadow="false"/>
    <body name="target" pos="{target}"/>
    <camera name="view" pos="{cam_pos}" mode="targetbody" target="target" fovy="30"/>
    {geoms}
  </worldbody>
</mujoco>"""

    os.makedirs(out_dir, exist_ok=True)
    shots = {
        "imu-holder.png": (holder_geom + "".join(mock_geoms), "-0.075 -0.065 0.075",
                           "-0.004 0 0.003"),
        "imu-holder-part.png": (holder_geom, "-0.06 -0.055 0.08", "-0.004 0 0.002"),
    }
    for name, (geoms, pos, target) in shots.items():
        model = mujoco.MjModel.from_xml_string(scene(geoms, pos, target))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        with mujoco.Renderer(model, 1100, 1400) as r:
            r.update_scene(data, camera="view")
            Image.fromarray(r.render()).save(os.path.join(out_dir, name))
        print("wrote", os.path.join(out_dir, name))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--render", action="store_true")
    args = ap.parse_args()
    out = os.path.join(ROOT, "build", "cad")
    os.makedirs(out, exist_ok=True)
    part = holder()
    stl = os.path.join(out, "imu_holder.stl")
    export_stl(part, stl)
    export_step(part, os.path.join(out, "imu_holder.step"))
    export_assembly(part, os.path.join(out, "imu_holder_assembly.step"))
    bb = part.bounding_box()
    print(f"imu_holder: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, "
          f"{part.volume / 1000:.2f} cm3, solids={len(part.solids())}")
    print(f"board centre {-MOUNT_X:.1f} mm ahead of the M3 screw line; board top "
          f"{SEAT_Z + PCB_T:.1f} mm above the deck")
    if args.render:
        render(stl, os.path.join(ROOT, "docs", "img"))


if __name__ == "__main__":
    main()
