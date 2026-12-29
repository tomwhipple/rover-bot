# Calibrating the head

After the camera or the pan head was changed, taken off or knocked: the board in front of the rover, one pan sweep, one command, and the
`slam_mount_*` keys for `/etc/rover.conf` come out with their uncertainties, or the reason why the recording is not good enough. About the method, and
what it gave on the old mast's recordings: [2026-12-18-head-calibration.md](2026-12-18-head-calibration.md).

**You need** the printed ChArUco board (5 x 7 squares of 36 mm, `~/Documents/rover-charuco-5x7-36mm.pdf`, printed at 100 %; check its 100 mm bar) taped flat
to something stiff, a ruler, the console, and a rover that runs the current code (`make deploy`; an older one does not name its mount in the recording).

## On the floor

1. Stand the rover on the floor it drives on, square to the place where the board will be.
2. Stand the board 60 cm ahead of the lens, facing it, upright or leaning back a little, its lower edge level. (50 to 80 cm is fine. At 60 cm
   the lens, 119 mm up and level, sees all of it whether the page stands on the floor or 6 cm above it.)
3. Measure the height of the lower edge of the lowest squares above the floor, at the left and at the right end seen from the rover, to half a millimetre.
   It is the squares' edge, not the paper's. **The command cannot notice a wrong number here**: the paper's edge instead puts the pitch about 1.4 degrees off,
   one row of squares too high 3.3 degrees, and it still says OK. So measure the top edge of the highest squares too: on an upright board it is 252 mm (7 x 36) above this one.
4. Measure the height of the lens's middle above the floor, to a millimetre or two.
5. `make slam-record REC=head-1` in a terminal. It stops the roverslam service for the recording.
6. `make console SIM=0` in another, and TAKE CONTROL. Leave the drive keys and the stick alone: the wheels must stay still.
7. Press Q six times (the head goes left, 5 degrees a press), then E twelve times, then Q six times. Wait a full second after each press.
   Nobody touches the rover or the board.
8. RELEASE, then Ctrl-C in the recording's terminal. The service starts again. (From a shell with no terminal, as an agent's, Ctrl-C does not reach the rover:
   give step 5 a length, `ARGS="--seconds 240 --no-save"`, and let it end.)
9. `make slam-fetch REC=head-1`. The two `FALLBACK` lines that the next command prints are expected: the lab has no run for a recording made by hand.
10. `make head-calibration REC=head-1 BOTTOM=15.5,15 HEIGHT=118.5` with your own numbers: `BOTTOM` is step 3's (left, right), `HEIGHT` step 4's.

Then roll the rover half a metre away and back by hand and do steps 2 to 10 once more as `head-2`. The two answers differ by how the body
happens to sit (0.5 to 1.1 degrees of pitch between the runs of 2026-12-06); no single recording shows that.
If they agree within that, put in the lines of one of them; if they are further apart, measure the two heights again and make a third.

## What comes out

- `OK`: the lines for `/etc/rover.conf` are printed, and the whole mount is in `build/head-calibration/head-1.conf`. Nothing is changed on the rover. Keep a copy
  of `/etc/rover.conf`, put the lines in, and `sudo systemctl restart roverslam`.
  Leave `slam_cam_calibrated` at 0: it also vouches for the floor scale, which this does not measure; it goes to 1 after the taped drive (rover-bot#42).
- `REFUSED`, with the reason and what to do about it: too few stops (wait longer at each), too narrow a sweep (under 35 degrees), the board further than 1 m
  or more than 45 degrees off, the board or the rover moved, the head is loose, no height given. Nothing is written, and an earlier answer under that name is gone.
- A key marked `not determined` keeps its setting.

It cannot give the pan's zero (the report says how far the camera at pan 0 is from the board's normal: the zero's error, if the rover stood square), the lens's
place ahead of the pan axis (held at the setting, the drawing's 27 mm; `LENS_AHEAD=mm` for another) or the floor scale (a taped drive).

**With a floor tag instead of the ruler:** lay the 80 mm tag36h11 tag (id 3) flat on the floor, 45 cm ahead of the lens, in front of the board, leave out steps 3 and 4,
and run `make head-calibration REC=head-1 FLOOR_TAG=3`. The lens's height is then measured from the tag, a check of the ruler.
Give `BOTTOM` and `HEIGHT` as well to use both.
