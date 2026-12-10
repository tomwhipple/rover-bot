"""tools/run_report.py on a small synthetic recording: a pivot, a leg that reaches its goal, a pivot, a leg that is STUCK (the estimate
does not move), a range stop, and a lab-camera session whose frames the report must cut at the right times (rover-bot#46)."""
import csv
import importlib.util
import math
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
TOOL = HERE.parents[2] / "tools" / "run_report.py"

spec = importlib.util.spec_from_file_location("run_report", TOOL)
assert spec is not None and spec.loader is not None
run_report = importlib.util.module_from_spec(spec)
sys.modules["run_report"] = run_report
spec.loader.exec_module(run_report)

BOOT0 = 1000.0           # the recording's boot clock at the first trace row (s)
WALL0 = 1_800_000_000.0  # and the wall clock there

HEADER = ("t_s,phase,x,y,heading,v,w,flags,range_cm,pan,cmd_lin,cmd_ang,legs,stations,stucks,holding,gyro,gyro_away,want,leg_m").split(",")


def build_trace():
    rows = []
    t = BOOT0
    st = dict(x=0.0, y=0.0, h=0.0, legs=0, stucks=0)

    def add(phase, v=0.0, w=0.0, flags=0, rng=200, want=0.0, leg_m=0.0, gyro=1):
        rows.append([f"{t:.3f}", phase, f"{st['x']:.4f}", f"{st['y']:.4f}", f"{st['h']:.4f}", f"{v:.3f}", f"{w:.3f}", flags, rng, "0.0",
                     "0.4", "0.0", st["legs"], 1, st["stucks"], 1, gyro, "0.00", f"{want:.4f}", f"{leg_m:.3f}"])

    for _ in range(5):
        add("sweep")
        t += 0.1
    # pivot to +90 degrees (1.5708 rad), 2 s, 0.8 rad/s then a little coast
    for i in range(20):
        st["h"] = min(math.pi / 2, st["h"] + 0.0785)
        add("turn", w=0.8, want=math.pi / 2)
        t += 0.1
    # leg 1: 0.6 m planned, reaches it (north: +y)
    st["legs"] = 1
    for i in range(40):
        st["y"] += 0.015
        add("drive", v=0.15, want=math.pi / 2, leg_m=0.6)
        t += 0.1
    for _ in range(5):
        add("settle")
        t += 0.1
    # pivot back to 0 with a reversal
    for i in range(10):
        st["h"] -= 0.12
        add("turn", w=-1.2, want=0.0)
        t += 0.1
    for i in range(4):
        st["h"] += 0.05
        add("turn", w=0.5, want=0.0)
        t += 0.1
    # leg 2: STUCK, the estimate does not move
    st["legs"] = 2
    for i in range(20):
        add("drive", flags=2 if i > 10 else 0, want=0.0, leg_m=1.0)
        t += 0.1
    st["stucks"] = 1
    for i in range(5):
        add("backoff")
        t += 0.1
    # leg 3: a range stop at 25 cm
    st["legs"] = 3
    for i in range(15):
        st["x"] += 0.012
        add("drive", v=0.12, want=0.0, leg_m=1.0, rng=200 if i < 12 else 25)
        t += 0.1
    for i in range(5):
        add("backoff", rng=25)
        t += 0.1
    add("finish")
    return rows


def write_recording(d: Path, trace):
    with open(d / "explore-trace.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(trace)
    t0 = float(trace[0][0])
    with open(d / "odom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ns", "index", "x_mm", "gain_l", "gain_r", "flags", "driven", "stuck_s", "meas_v_mps", "pred_v_mps"])
        for i in range(0, len(trace), 3):
            tt = float(trace[i][0])
            w.writerow([int(tt * 1e9), i, 0, 0.07 + i * 1e-4, 0.07 - i * 1e-4, 0, 1, 0.0, 0.0, 0.1])
    (d / "meta.txt").write_text("started_boot_ns=%d\nstarted_wall_ns=%d\nframes_written=3\nimu_status=on\n" % (int(t0 * 1e9), int(WALL0 * 1e9)))
    (d / "run.txt").write_text("started_by=map_command\nend_reason=done\nmap_dir_name=map-test\n")
    # events.bin: gyro reports (kind 16, first byte 2) every 10 ms with one 120 ms hole at +3 s
    with open(d / "events.bin", "wb") as f:
        tt = t0
        while tt < t0 + 8:
            if abs(tt - (t0 + 3.0)) < 0.004:
                tt += 0.12
            f.write(struct.pack("<qHHI", int(tt * 1e9), 16, 0, 4) + bytes([2, 0, 0, 0]))
            tt += 0.01


def write_lab(root: Path, t_first: float, t_last: float):
    video = root / "sess-1" / "video"
    video.mkdir(parents=True)
    blobs = bytearray()
    lines = ["capture_ns,offset,length"]
    t = t_first
    n = 0
    while t <= t_last:
        data = b"JPEG%06d" % n
        lines.append("%d,%d,%d" % (int(t * 1e9), len(blobs), len(data)))
        blobs += data
        t += 0.1
        n += 1
    (video / "lab-emeet-1.frames.csv").write_text("\n".join(lines) + "\n")
    (video / "lab-emeet-1.mjpg").write_bytes(bytes(blobs))


def test_report_on_a_synthetic_recording(tmp_path, capsys):
    run = tmp_path / "run"
    run.mkdir()
    write_recording(run, build_trace())
    write_lab(tmp_path / "lab", WALL0 - 5, WALL0 + 30)
    rc = run_report.main([str(run), "--lab-root", str(tmp_path / "lab")])
    text = capsys.readouterr().out
    assert rc == 0
    assert (run / "report" / "report.txt").read_text() == text

    legs = text[text.index("STRAIGHT LEGS"):text.index("PIVOTS")]
    assert "leg 1 " in legs and "ended: goal (0.58 m of 0.60 m planned)" in legs
    assert "STUCK" in legs and "0.00 m by the estimate" in legs  # the stuck leg: the estimate at 0 m
    assert "range stop at 25 cm" in legs
    assert "1 stuck, 1 range stop(s)" in legs

    pivots = text[text.index("PIVOTS"):text.index("EVERY STUCK")]
    assert "(to +90.0)" in pivots          # radians in the trace, degrees in the report
    assert "1 reversal(s)" in pivots
    stops = text[text.index("EVERY STUCK"):text.index("GYRO")]
    assert stops.count("STUCK at") == 1 and stops.count("RANGE STOP at") == 1
    assert "25" in stops

    gyro = text[text.index("GYRO"):text.index("WHEEL GAINS")]
    assert "1 gap(s) over 50 ms" in gyro
    assert "WHEEL GAINS" in text and "min" in text and "end" in text

    frames = run / "report" / "frames"
    names = sorted(p.name for p in frames.iterdir())
    for want in ("leg01-start.jpg", "leg01-end.jpg", "leg02-start.jpg", "leg02-stuck.jpg", "leg03-rangestop.jpg"):
        assert want in names, names
    # the frame for leg 2's stuck is the lab frame nearest that moment (start of the trace + the legs' time)
    trace = build_trace()
    t_stuck = next(float(r[0]) for i, r in enumerate(trace[1:], 1) if r[1] == "backoff" and trace[i - 1][1] == "drive")
    want_wall = WALL0 + (t_stuck - 0.1 - BOOT0)
    data = (frames / "leg02-stuck.jpg").read_bytes()
    n = int(data[4:])
    assert abs((-5 + 0.1 * n) - (want_wall - WALL0)) < 0.2, (n, want_wall)


def test_camera_stop_is_reported_with_its_reading_and_frame(tmp_path, capsys):
    """A trace with the camera columns: the stop is the camera's, in the explorer's words, and the rover's own frame is saved."""
    run = tmp_path / "run"
    run.mkdir()
    cols = HEADER + ["cam_foot_cm", "cam_bearing", "cam_vouch", "cam_stop_cm", "cam_n", "stop_n", "stop_by", "stop_range_cm", "stop_bearing",
                     "stop_need_cm", "stop_along_m", "stop_frame_ms"]
    rows: list[list[object]] = []
    t = BOOT0
    for i in range(12):
        rows.append([f"{t:.3f}", "drive", f"{0.01 * i:.4f}", "0", "0", "0.15", "0", 0, 0, "0", "0.15", "0", 1, 1, 0, 1, 1, "0", "0", "1.0",
                     "80", "-3.0", 1, "72", 0, 0, "none", "0", "0", "0", "0", "0"])
        t += 0.1
    for i in range(4):
        rows.append([f"{t:.3f}", "backoff", "0.1", "0", "0", "0", "0", 0, 0, "0", "0", "0", 1, 1, 0, 1, 1, "0", "0", "1.0",
                     "61", "-4.0", 0, "72", 2, 1, "camera", "61", "-4.0", "72", "0.110", f"{(BOOT0 + 1.1) * 1000:.0f}"])
        t += 0.1
    rows.append([f"{t:.3f}", "finish", *(["0"] * (len(cols) - 2))])
    with open(run / "explore-trace.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(rows)
    # frames.idx / frames.bin: three frames, the middle one at the stop's frame time
    blobs, idx = bytearray(), bytearray()
    for k, tt in enumerate((BOOT0 + 1.0, BOOT0 + 1.1, BOOT0 + 1.2)):
        data = b"ROVER%03d" % k
        idx += struct.pack("<qqQII", int(tt * 1e9), int(tt * 1e9), len(blobs), len(data), 0)
        blobs += data
    (run / "frames.idx").write_bytes(bytes(idx))
    (run / "frames.bin").write_bytes(bytes(blobs))
    rc = run_report.main([str(run), "--no-frames"])
    text = capsys.readouterr().out
    assert rc == 0
    assert "camera stop: nearest floor end 0.61 m at bearing -4 deg, stop distance 0.72 m" in text
    assert "the camera, not the sonar" in text and "1 range stop(s)" in text
    assert (run / "report" / "frames" / "camera-stop01.jpg").read_bytes() == b"ROVER001"


def test_report_without_lab_session_or_run_txt(tmp_path, capsys):
    run = tmp_path / "run"
    run.mkdir()
    write_recording(run, build_trace())
    (run / "run.txt").unlink()
    (run / "events.bin").unlink()
    rc = run_report.main([str(run), "--lab-root", str(tmp_path / "nothing")])
    text = capsys.readouterr().out
    assert rc == 0
    assert "no run.txt" in text and "no events.bin" in text and "no lab session" in text


def test_report_says_who_chose_and_why(tmp_path, capsys):
    """rover-bot#148: explore-decisions.csv gives each leg its chooser and the words, and the run its totals."""
    run = tmp_path / "run"
    run.mkdir()
    write_recording(run, build_trace())
    head = "t_s,decision,source,asked,offered,reachable,own_id,taken_id,waited_s,took_s,director,reason\n"
    rows = [f"{BOOT0 + 0.2:.3f},0,onboard,0,1,1,1,1,0.00,0.00,,the only frontier it can reach: not asked\n",
            f"{BOOT0 + 2.1:.3f},1,director,1,4,4,2,3,2.75,2.70,qwen4@mac,the doorway on the left is unseen floor\n",
            f"{BOOT0 + 6.1:.3f},2,late,1,4,3,2,2,8.00,0.00,,no choice came within 8 s\n"]
    (run / "explore-decisions.csv").write_text(head + "".join(rows))
    rc = run_report.main([str(run), "--no-frames"])
    text = capsys.readouterr().out
    assert rc == 0
    legs = text[text.index("STRAIGHT LEGS"):text.index("WHERE NEXT")]
    assert "frontier #3 chosen by director (decision 1, stood 2.8 s waiting for the director): the doorway on the left is unseen floor" in legs
    where = text[text.index("WHERE NEXT"):text.index("PIVOTS")]
    assert "3 decision(s), 2 asked of the director" in where
    assert "director 1, late 1, onboard 1" in where
    assert "differed from the rover's own 1 time(s)" in where
    assert "stood waiting 10.8 s in all (mean 5.38 s, longest 8.00 s)" in where


def test_report_has_a_go_home_section(tmp_path, capsys):
    """rover-bot#149: the trace's `home` column gives the phases, run.txt's home_run_* the park estimate."""
    run = tmp_path / "run"
    run.mkdir()
    trace = build_trace()
    for i, row in enumerate(trace):  # the trace's `home` column, the last column: approach, then search, then final, then parked
        row.append("approach" if i < 70 else "search" if i < 85 else "final" if i < 100 else "parked")
    header = HEADER + ["home"]
    with open(run / "explore-trace.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(trace)
    (run / "run.txt").write_text("started_by=map_command\nend_reason=done\nend_text=home: parked on the marker, error 0.08 m\nhome_run_mode=home\n"
                                 "home_run_went_home=1\nhome_run_parked=1\nhome_run_marker_seen=1\nhome_run_park_error_m=0.080\n"
                                 "home_run_approach_s=12.5\nhome_run_search_s=6.0\nhome_run_final_s=9.0\nhome_run_final_legs=1\n")
    rc = run_report.main([str(run), "--no-frames"])
    text = capsys.readouterr().out
    assert rc == 0
    sec = text[text.index("GO HOME"):text.index("PIVOTS")] if "PIVOTS" in text[text.index("GO HOME"):] else text[text.index("GO HOME"):]
    assert "mode home, went home yes, parked yes, marker SEEN, park error estimated 0.080 m" in sec
    assert "seconds: approach 12.5, search 6.0, final 9.0" in sec
    for ph in ("approach", "search", "final", "parked"):
        assert ph in sec
    # a run that did not go home has no such section
    (tmp_path / "plain").mkdir()
    write_recording(tmp_path / "plain", build_trace())
    run_report.main([str(tmp_path / "plain"), "--no-frames"])
    assert "GO HOME" not in capsys.readouterr().out


def test_report_needs_a_trace(tmp_path, capsys):
    (tmp_path / "empty").mkdir()
    assert run_report.main([str(tmp_path / "empty")]) == 2
    assert "no explorer trace" in capsys.readouterr().err
