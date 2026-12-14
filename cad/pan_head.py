"""Pan head: one printed part that sits on the pan servo's horn and carries the Pi camera and the
VL53L8CX time-of-flight carrier side by side, both looking forward (#143). It takes the place of
Parallax's aluminium bracket and the Ping))).

    python cad/pan_head.py            # build/cad/pan_head.{stl,step}, pan_head_assembly.step
    python cad/pan_head.py --render   # also docs/img/pan-head*.png (needs mujoco)

Needs build123d. Frame = the head's at pan 0 and the print's: x forward, y left, z up; the origin
is on the pan axis, on the horn's top face, which is the head's underside (and the bed).
Dimensions are in mm; sources are in docs/pan-head.md.
"""
import argparse
import math
import os
import sys

from build123d import (Box, Color, Compound, Cylinder, Polygon, Pos, Rot, export_step, export_stl,
                       extrude)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Pololu 3419, VL53L8CX carrier (Pololu's dimension drawing of 2024-02-14 and STEP model).
# u across the board from the edge with the 9-pin row, v along it; the sensor side is the top.
TOF_W, TOF_L, TOF_PCB_T = 12.7, 22.86, 1.02
TOF_HOLES = ((10.16, 2.54), (10.16, 20.32))          # two, 2.18 across, for M2
TOF_SENSOR = (6.3, 11.4)                             # the sensor's centre
TOF_SENSOR_H = 1.8                                   # its face above the board
TOF_ROW9_U, TOF_ROW9_V = 1.27, (1.27, 21.59)         # 9 pins, 2.54 pitch
TOF_ROW4_U, TOF_ROW4_V = 11.43, (6.35, 13.97)        # 4 pins
TOF_FOV_HALF_DIAG = 32.5                             # 65 degrees across the diagonal (45 each way)

# Raspberry Pi Camera Rev 1.3, connector up (rover.conf: camera_rotation = 180). Hole pattern
# measured 2026-11-27 (about 21.2 x 12.6); the lens is level with the hole pair nearer the connector.
CAM_W, CAM_H, CAM_PCB_T = 25.0, 24.0, 1.0
CAM_HOLE_DY = 21.0
CAM_HOLES_Z = (2.0, 14.5)      # above the board's lower edge
CAM_CONN_ZONE = 5.5            # the ribbon connector's strip on the back, at the top edge
CAM_LENS_HALF, CAM_LENS_H = 4.0, 5.5   # the lens holder, in front of the board         MEASURE

# The servo's horn (Parallax 900-00005, 25-tooth spline). Parallax's guides give no drawing of the
# horn, so the head takes any horn with holes on two lines at right angles through the axis:
# screws go down through radial slots into the horn's own holes. The slots are on the diagonals:
# the horn's arms lie at 45 degrees to the head's forward direction.
HORN_SCREW_ACCESS_D = 9.0      # over the horn's centre screw: its head and a screwdriver   MEASURE
SLOT_W = 2.3                   # an M2 self-tapping screw
SLOT_R = (6.0, 14.0)           # the horn's holes anywhere in this range of radius          MEASURE
SCREW_HEAD_D = 4.0             # M2 pan head
SLOT_ANGLES = (45, 135, 225, 315)   # from forward, about the pan axis

PILOT_D = 1.8                  # an M2 screw cuts its own thread
BASE_T = 3.0
BASE_R = 19.0
PLATE_T = 2.8
PLATE_X1 = 20.4                # the face plate's front
PLATE_X0 = PLATE_X1 - PLATE_T
PLATE_Y = (-19.0, 31.0)
CAM_STANDOFF = 3.0             # camera board behind its rails: room for the connector (2.6)
RAIL_Y = (9.0, 13.0)           # a rail's inner and outer face from the lens's line; the screw is at 10.5
CAM_Z0 = BASE_T + 1.0          # the camera board's lower edge
GAP = 2.0                      # camera board to ToF board
PIN_CLEAR = 0.3                # around a header's housing (2.54 wide) in its window
GUSSET_T, GUSSET_LEG = 1.6, 13.0
TIE_D = 3.5                    # a cable tie through each gusset

LENS_Z = CAM_Z0 + CAM_HOLES_Z[1]
CAM_SEAT_X = PLATE_X1 + CAM_STANDOFF
CAM_PLATE_TOP = CAM_Z0 + CAM_H - CAM_CONN_ZONE - 1.0
CAM_HOLES = tuple((sy * CAM_HOLE_DY / 2, CAM_Z0 + z) for sy in (-1, 1) for z in CAM_HOLES_Z)
LENS_X = CAM_SEAT_X + CAM_PCB_T + CAM_LENS_H

# The ToF board stands upright, its back on the plate, the 9-pin row beside the camera, the sensor's
# centre at the lens's height.
TOF_Y0 = CAM_W / 2 + GAP
TOF_Z0 = LENS_Z - TOF_SENSOR[1]
TOF_TOP = TOF_Z0 + TOF_L + 1.5
TOF_FACE_X = PLATE_X1 + TOF_PCB_T + TOF_SENSOR_H


def tof_yz(u, v):
    return TOF_Y0 + u, TOF_Z0 + v


HALF_PIN = 1.27 + PIN_CLEAR
ROW9_WIN_Y = (TOF_Y0 - PIN_CLEAR, TOF_Y0 + TOF_ROW9_U + HALF_PIN)
ROW9_WIN_Z0 = TOF_Z0 + TOF_ROW9_V[0] - HALF_PIN
ROW4_WIN_Y = (TOF_Y0 + TOF_ROW4_U - HALF_PIN, TOF_Y0 + TOF_W + PIN_CLEAR)
ROW4_WIN_Z = (TOF_Z0 + TOF_ROW4_V[0] - HALF_PIN, TOF_Z0 + TOF_ROW4_V[1] + HALF_PIN)
GUSSET_Y = ((PLATE_Y[0], PLATE_Y[0] + GUSSET_T), (PLATE_Y[1] - GUSSET_T, PLATE_Y[1]))
SLOT_DIRS = tuple((math.cos(math.radians(a)), math.sin(math.radians(a))) for a in SLOT_ANGLES)


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def xcyl(x0, x1, y, z, d):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, x1 - x0)


def ycyl(y0, y1, x, z, d):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(d / 2, y1 - y0)


def head():
    part = Pos(0, 0, BASE_T / 2) * Cylinder(BASE_R, BASE_T)
    part += box(0, PLATE_X1, PLATE_Y[0], PLATE_Y[1], 0, BASE_T)
    # Face plate: low behind the camera (the ribbon folds back over it), tall behind the ToF board.
    part += box(PLATE_X0, PLATE_X1, PLATE_Y[0], ROW9_WIN_Y[0], 0, CAM_PLATE_TOP)
    part += box(PLATE_X0, PLATE_X1, ROW9_WIN_Y[0], ROW9_WIN_Y[1], 0, ROW9_WIN_Z0)
    part += box(PLATE_X0, PLATE_X1, ROW9_WIN_Y[1], PLATE_Y[1], 0, TOF_TOP)
    part -= box(PLATE_X0 - 1, PLATE_X1 + 1, ROW4_WIN_Y[0], ROW4_WIN_Y[1], ROW4_WIN_Z[0],
                ROW4_WIN_Z[1])
    # Camera rails: upright, so they print without overhang; the board's back lies on their fronts.
    for y0, y1 in ((-RAIL_Y[1], -RAIL_Y[0]), RAIL_Y):
        part += box(PLATE_X1, CAM_SEAT_X, y0, y1, 0, CAM_PLATE_TOP)
    for y0, y1 in GUSSET_Y:
        tri = Polygon((PLATE_X0 - GUSSET_LEG, BASE_T), (PLATE_X0, BASE_T),
                      (PLATE_X0, BASE_T + GUSSET_LEG), align=None)
        part += Pos(0, y1, 0) * Rot(90, 0, 0) * extrude(tri, amount=y1 - y0)
        part -= ycyl(y0 - 1, y1 + 1, PLATE_X0 - 3.6, BASE_T + 3.5, TIE_D)
    for y, z in CAM_HOLES:
        part -= xcyl(PLATE_X0 - 1, CAM_SEAT_X + 1, y, z, PILOT_D)
    for u, v in TOF_HOLES:
        y, z = tof_yz(u, v)
        part -= xcyl(PLATE_X0 - 1, PLATE_X1 + 1, y, z, PILOT_D)
    part -= Pos(0, 0, BASE_T / 2) * Cylinder(HORN_SCREW_ACCESS_D / 2, BASE_T + 1)
    mid, length = (SLOT_R[0] + SLOT_R[1]) / 2, SLOT_R[1] - SLOT_R[0]
    for a in SLOT_ANGLES:
        slot = Pos(mid, 0, BASE_T / 2) * Box(length, SLOT_W, BASE_T + 1)
        for r in SLOT_R:
            slot += Pos(r, 0, BASE_T / 2) * Cylinder(SLOT_W / 2, BASE_T + 1)
        part -= Rot(0, 0, a) * slot
    return part


def checks():
    """What the layout has to keep true, on the nominal geometry. Returns the lines to print."""
    head_r = SCREW_HEAD_D / 2
    for dx, dy in SLOT_DIRS:
        x, y = dx * SLOT_R[1], dy * SLOT_R[1]
        assert x + head_r < PLATE_X0 - 0.5, "a horn screw's head meets the face plate"
        assert y - head_r > GUSSET_Y[0][1] or x + head_r < PLATE_X0 - GUSSET_LEG, \
            "a horn screw's head meets the gusset"
    assert SLOT_R[1] + SLOT_W / 2 + 2.0 <= BASE_R, "a slot too near the base's edge"
    assert RAIL_Y[1] < ROW9_WIN_Y[0], "a camera rail in the 9-pin window"
    assert min(CAM_HOLE_DY / 2 - PILOT_D / 2 - RAIL_Y[0], RAIL_Y[1] - CAM_HOLE_DY / 2 - PILOT_D / 2) >= 0.6 - 1e-9, \
        "too little rail beside a camera screw"
    lo, hi = (tof_yz(*h)[1] for h in TOF_HOLES)
    assert ROW4_WIN_Z[0] - (lo + PILOT_D / 2) >= 1.0 and (hi - PILOT_D / 2) - ROW4_WIN_Z[1] >= 1.0, \
        "too little plate between a ToF screw and the 4-pin window"
    assert TOF_Z0 >= BASE_T, "the ToF board below the base's top"
    # The nearest thing in front of the sensor's face is the lens holder's corner: its angle off the
    # sensor's axis against the field's half diagonal.
    sy, sz = tof_yz(*TOF_SENSOR)
    assert abs(sz - LENS_Z) < 1e-9
    lateral = sy - CAM_LENS_HALF
    off_axis = math.degrees(math.atan2(lateral, LENS_X - TOF_FACE_X))
    assert off_axis > TOF_FOV_HALF_DIAG + 20, "the lens holder inside the sensor's field"
    reach = max(math.hypot(LENS_X, CAM_W / 2), math.hypot(PLATE_X1 + TOF_PCB_T, TOF_Y0 + TOF_W),
                BASE_R)
    return [
        f"lens: {LENS_X - CAM_LENS_H / 2:.1f} mm ahead of the pan axis, on it sideways, "
        f"{LENS_Z:.1f} mm above the horn's top face",
        f"ToF sensor: face {TOF_FACE_X:.1f} mm ahead of the axis, {sy:.1f} mm to its left, at the "
        f"lens's height",
        f"lens holder is {off_axis:.0f} degrees off the sensor's axis (field half diagonal "
        f"{TOF_FOV_HALF_DIAG})",
        f"camera rails: {2 * RAIL_Y[0]:.1f} mm apart, {CAM_HOLE_DY / 2 - PILOT_D / 2 - RAIL_Y[0]:.1f} mm of rail "
        f"inside each screw's pilot",
        f"sweep radius about the pan axis: {reach:.1f} mm",
    ]


def mocks():
    """Boards, screws, horn and servo, for the renders and the CAD view. The horn and the servo are
    stand-ins (a four-arm horn, the guide's overall case size); nothing in the head depends on
    their outline."""
    green, dark, steel, gold = (0.1, 0.45, 0.2), (0.08, 0.08, 0.08), (0.6, 0.6, 0.62), (0.85, 0.7, 0.2)
    cx0, cx1 = CAM_SEAT_X, CAM_SEAT_X + CAM_PCB_T
    parts = [
        ("camera_board", box(cx0, cx1, -CAM_W / 2, CAM_W / 2, CAM_Z0, CAM_Z0 + CAM_H), green),
        ("camera_lens", box(cx1, LENS_X, -CAM_LENS_HALF, CAM_LENS_HALF, LENS_Z - CAM_LENS_HALF,
                            LENS_Z + CAM_LENS_HALF), dark),
        ("camera_connector", box(cx0 - 2.6, cx0, -10.5, 10.5, CAM_Z0 + CAM_H - CAM_CONN_ZONE,
                                 CAM_Z0 + CAM_H), (0.85, 0.8, 0.7)),
        ("camera_ribbon", box(cx0 - 1.5, cx0 - 1.3, -8, 8, CAM_Z0 + CAM_H, CAM_Z0 + CAM_H + 12),
         (0.95, 0.95, 0.95)),
    ]
    tx0, tx1 = PLATE_X1, PLATE_X1 + TOF_PCB_T
    parts.append(("tof_board", box(tx0, tx1, TOF_Y0, TOF_Y0 + TOF_W, TOF_Z0, TOF_Z0 + TOF_L),
                  (0.05, 0.35, 0.15)))
    sy, sz = tof_yz(*TOF_SENSOR)
    parts.append(("vl53l8cx", box(tx1, TOF_FACE_X, sy - 3.2, sy + 3.2, sz - 1.5, sz + 1.5), dark))
    for name, u, (v0, v1) in (("row9", TOF_ROW9_U, TOF_ROW9_V), ("row4", TOF_ROW4_U, TOF_ROW4_V)):
        y, z0 = tof_yz(u, v0)
        z1 = TOF_Z0 + v1
        parts.append((f"header_{name}", box(tx0 - 2.54, tx0, y - 1.27, y + 1.27, z0 - 1.27,
                                            z1 + 1.27), dark))
        n = round((v1 - v0) / 2.54) + 1
        for i in range(n):
            parts.append((f"pin_{name}_{i}", Pos(tx0 - 2.54 - 3.0, y, z0 + i * 2.54) *
                          Box(6.0, 0.64, 0.64), gold))
    for i, (u, v) in enumerate(TOF_HOLES):
        y, z = tof_yz(u, v)
        parts.append((f"tof_screw{i}", xcyl(tx1, tx1 + 1.3, y, z, 3.8), steel))
    for i, (y, z) in enumerate(CAM_HOLES):
        parts.append((f"cam_screw{i}", xcyl(cx1, cx1 + 1.3, y, z, 3.8), steel))
    horn = Pos(0, 0, -1.0) * Cylinder(5.5, 2.0)
    for a in SLOT_ANGLES[:2]:
        horn += Rot(0, 0, a) * box(-19, 19, -3, 3, -2, 0)
    parts.append(("horn_standin", horn, (0.12, 0.12, 0.12)))
    for i, (dx, dy) in enumerate(SLOT_DIRS):
        parts.append((f"horn_screw{i}", Pos(dx * 10.0, dy * 10.0, BASE_T + 0.65) *
                      Cylinder(SCREW_HEAD_D / 2, 1.3), steel))
    servo = box(-30.4, 10.1, -9.5, 9.5, -42.6, -6.6) + box(-37.9, 17.9, -9.5, 9.5, -17.1, -14.6)
    servo += Pos(0, 0, -4.3) * Cylinder(3.0, 4.6)
    parts.append(("servo_standin", servo, (0.2, 0.2, 0.22)))
    return parts


def export_assembly(part, path):
    children = []
    for name, shape, rgb in [("pan_head", part, (0.95, 0.5, 0.1))] + mocks():
        shape.label, shape.color = name, Color(*rgb)
        children.append(shape)
    export_step(Compound(label="pan_head_assembly", children=children), path)


def render(stl_path, out_dir):
    if sys.platform == "darwin":
        os.environ.setdefault("MUJOCO_GL", "cgl")
    import mujoco
    from PIL import Image

    mesh_dir = os.path.dirname(stl_path)
    assets = [f'<mesh name="pan_head" file="{os.path.basename(stl_path)}" scale="0.001 0.001 0.001"/>']
    head_geom = '<geom type="mesh" mesh="pan_head" rgba="0.95 0.5 0.1 1"/>'
    mock_geoms = []
    for name, shape, rgb in mocks():
        if name.startswith("pin_"):
            b = shape.bounding_box()
            c, s = b.center(), b.size
            mock_geoms.append(f'<geom type="box" pos="{c.X/1e3} {c.Y/1e3} {c.Z/1e3}" '
                              f'size="{s.X/2e3} {s.Y/2e3} {s.Z/2e3}" rgba="{rgb[0]} {rgb[1]} {rgb[2]} 1"/>')
            continue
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
    <light pos="0.3 -0.2 0.4" dir="-0.6 0.4 -0.7" diffuse="0.5 0.5 0.5" castshadow="false"/>
    <body name="target" pos="{target}"/>
    <camera name="view" pos="{cam_pos}" mode="targetbody" target="target" fovy="30"/>
    {geoms}
  </worldbody>
</mujoco>"""

    os.makedirs(out_dir, exist_ok=True)
    everything = head_geom + "".join(mock_geoms)
    shots = {
        "pan-head.png": (everything, "0.14 -0.10 0.075", "0.005 0.004 -0.004"),
        "pan-head-rear.png": (everything, "-0.12 0.10 0.085", "0.005 0.004 0.0"),
        "pan-head-part.png": (head_geom, "0.095 -0.07 0.085", "0.004 0.006 0.012"),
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
    notes = checks()
    part = head()
    stl = os.path.join(out, "pan_head.stl")
    export_stl(part, stl)
    export_step(part, os.path.join(out, "pan_head.step"))
    export_assembly(part, os.path.join(out, "pan_head_assembly.step"))
    bb = part.bounding_box()
    assert len(part.solids()) == 1, "the head is not one solid"
    print(f"pan_head: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, "
          f"{part.volume / 1000:.2f} cm3, solids={len(part.solids())}")
    for line in notes:
        print(line)
    if args.render:
        render(stl, os.path.join(ROOT, "docs", "img"))


if __name__ == "__main__":
    main()
