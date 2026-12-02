# PacBot arena localization

An overhead camera watches the PacBot arena and reports where your bot is (its
cell and which way it faces) over MQTT, about 30 times a second. Your firmware
subscribes to these messages; it needs no camera code of its own.

The script keeps itself correct while things change around it:

- **Lighting changes.** It sets the camera's exposure itself, judging brightness
  from the white mat rather than the whole room.
- **The bot is picked up and put down elsewhere.** It is found again within a few frames.
- **The arena or camera gets bumped.** It notices, stops sending positions, and
  re-measures the arena as soon as it is still again.
- **The camera drops off USB.** It reconnects by itself.
- **Your firmware needs to know whether to trust the position.** A status message
  says whether the position is live, and the broker announces `offline` if the
  script stops or crashes.

## Contents

| File | What it is |
|---|---|
| `maze_localize.py` | The localization script. All settings are in the `CONFIG` section at the top. |
| `calibrate_camera.py` | Lens calibration with a printed checkerboard (step 4). No ROS needed. |
| `README.md` | This file. |
| `camera_calibration.json` | Created by `calibrate_camera.py`: your camera's lens calibration. `maze_localize.py` loads it automatically. |
| `calibration_images/` | Created by `calibrate_camera.py`: the views it captured, so you can recalibrate from them later. |
| `calibration.npz` | Created by `maze_localize.py` on first run: the saved arena measurement. |

## What you need

- **The PacBot mat**, printed at 100% scale from the official PDF
  (`PacBot_Flex_1h_White_RedGrid_Numbered_CMYK_8.25x9.2ft.pdf`): a 13 × 13 grid of
  18.72 cm cells, 8 ft edge to edge, with ArUco markers 0–3 printed in its four
  corners. Lay it flat and smooth out wrinkles. Check the print with a tape
  measure: from outer red line to outer red line it should be 243.4 cm in both
  directions. Flex prints can come out stretched, and a difference of a few cm
  shows up as position errors of about 1–2 cm near the edges.
- **A marker on top of your bot**: ArUco dictionary `DICT_4X4_50`, ID 5. See
  [Making the bot marker](#making-the-bot-marker).
- **A USB webcam** that does 1920 × 1080 at 30 fps (MJPG), mounted overhead so it
  sees all four corner markers. Fixed focus is best: its lens calibration then
  stays valid. The reference rig uses a Lenovo FHD webcam about 2.45 m above the mat.
- **A calibration board**: a checkerboard of 15 × 9 squares of 17 mm (the calib.io
  pattern "9x15, Checker Size: 17 mm"), printed at 100% and glued flat on stiff
  card. `python3 calibrate_camera.py --pattern board.pdf` makes the same board.
- **A Linux computer.** Tested on Ubuntu 22.04 with Python 3.10. Windows and macOS
  are not supported yet: the camera code uses Linux's V4L2 camera interface.
- **An MQTT broker (Mosquitto) on the same computer.**

## Installation

```bash
sudo apt install mosquitto mosquitto-clients v4l-utils
pip install "opencv-python>=4.7" numpy "paho-mqtt>=2.0"
```

paho-mqtt must be version 2 or newer. OpenCV must be 4.7 or newer for the ArUco
API the script uses. Tested with OpenCV 5.0, paho-mqtt 2.1 and NumPy 2.2;
OpenCV 4.x has not been tested.

Mosquitto 2 only accepts connections from the same computer by default. To let
your bot connect over Wi-Fi, create `/etc/mosquitto/conf.d/pacbot.conf` with:

```
listener 1883 0.0.0.0
allow_anonymous true
```

then run `sudo systemctl restart mosquitto`. This opens the broker to anyone on
your network, so use it on a network you trust.

## Setting up

### 1. Mount the camera

- Point it straight down at the middle of the arena. A small tilt is fine.
- All four corner markers must be in the picture, with some margin to spare.
- The bot's marker should appear at least about 20 pixels wide. On the reference
  rig a 4.8 cm marker seen from 2.45 m is about 20 pixels.

### 2. Find your camera

```bash
v4l2-ctl --list-devices        # which /dev/videoN is your webcam
ls -l /dev/v4l/by-id/          # its stable name
```

Use the `/dev/v4l/by-id/...-video-index0` path for `VIDEO_SOURCE`. Unlike
`/dev/videoN` numbers, it stays the same when cameras are replugged. A plain
index such as `0` also works.

### 3. Edit the settings

These settings in the `CONFIG` section of `maze_localize.py` **must** match your setup:

| Setting | Set it to | If it's wrong |
|---|---|---|
| `VIDEO_SOURCE` | Your camera (step 2). | The camera doesn't open. |
| `CAMERA_MATRIX`, `DIST_COEFFS` | Nothing to edit: run `calibrate_camera.py` (step 4), whose result replaces them automatically. | Without a calibration, the reference webcam's values are used and positions are off, worst near the arena edges. |
| `BOT_ID` | Your marker's ID (default 5). | The bot is never found. |
| `BOT_MARKER_SIZE_CM` | Side of your marker's black square, in cm. | Detections smaller than 0.7× or larger than 1.3× this are rejected, so the bot is never found. |
| `BOT_MARKER_HEIGHT_CM` | Height of the marker above the floor, in cm. | Positions shift, more so towards the arena edges: a 10 cm mistake can move them by about 9 cm. |
| `HEADING_OFFSET_DEG` | See step 5. | Headings are rotated. |
| `CAMERA_BRIGHTNESS` | `0` | This value is left on the camera when the script exits. The reference rig's camera needed −64. |

Leave `CAPTURE_WIDTH` and `CAPTURE_HEIGHT` at 1920 × 1080 unless your camera can't
do it. The lens calibration is only valid at the resolution it was made at.

With `AUTO_EXPOSURE_CONTROL = True`, the script sets the exposure itself using
standard UVC webcam units: exposure in 0.1 ms steps up to 30 ms, gain 0–100.
Check your camera's ranges with `v4l2-ctl -d /dev/videoN --list-ctrls`. If the
picture goes black or white, or the exposure line in the window never settles,
set it to `False` to use the camera's own auto-exposure. You then lose the
mat-based adjustment to lighting changes.

### 4. Calibrate the camera lens

Every lens bends the picture a little differently, so `maze_localize.py` needs
your camera's lens calibration. `calibrate_camera.py` measures it with the
printed checkerboard. Do this once per camera.

1. **Print the board**: 15 × 9 squares of 17 mm, from calib.io or with
   `python3 calibrate_camera.py --pattern board.pdf`. Print at 100% (actual size),
   check the 100 mm bar with a ruler, and glue the board flat on stiff card.
   Flatness matters a lot; the exact print scale doesn't.
2. **Close `maze_localize.py`** (only one program can use the camera), then run:
   ```bash
   python3 calibrate_camera.py
   ```
   It opens the camera set in `VIDEO_SOURCE`, at 1920 × 1080.
3. **Move the board through the routine below**, holding it still for about a
   second at each spot until `Captured view N` appears (`space` captures by
   hand). Each captured view leaves a green outline in the window, so aim for
   green everywhere. Sliding the board around flat is not enough: the
   calibration needs different positions, distances and tilts.
   - **Positions:** at about 60–80 cm from the camera (the board about a quarter
     of the picture wide), visit 9 places in the picture: the four corners, the
     middle of each edge, and the centre. In the corners, push the board's
     corner right into the picture's corner, keeping the whole board visible.
   - **Tilts:** repeat those places with the board tilted 30–45° (not more than
     about 60°), lifting a different edge each time: left, right, near, far.
     Tilted views in the corners are the most valuable.
   - **Distances:** add 4–5 views close (about 40 cm, the board filling half the
     picture or more) and 4–5 far (about 110–120 cm).
   - **Avoid:** sweeping the board back and forth in the middle (it adds views
     but no information), keeping it moving, and letting part of it leave the picture.

   Stop at 30–40 views, once all four X / Y / Size / Skew bars are green and
   the outlines reach every corner.
4. **Press `c`** once you have at least 15 views (30 or more is better). The
   result is printed and saved to `camera_calibration.json`, in this folder. Press
   `d` to see the corrected picture: straight edges should look straight. If you
   close the window without pressing `c`, it calibrates and saves anyway, as long
   as at least 15 views were captured.

`maze_localize.py` loads `camera_calibration.json` by itself at startup. Its
log says which calibration it is using, for example
`Lens calibration: camera_calibration.json (32 views, 0.31 px error, ...)`.

Reading the result: an error below 0.5 px is good and below 1 px acceptable. If
it's higher, or there's a warning that the board never reached a corner of the
picture, calibrate again.

Tips:

- **The board must be close to the camera.** Lying on the mat 2.45 m below, it
  is far too small in the picture (`Board too far`). With the camera already
  mounted, hold the board up under it, 40–120 cm away; a ladder helps for the
  close views. You can also calibrate before mounting the camera: a fixed-focus
  webcam keeps its calibration when mounted, as long as the resolution stays
  1920 × 1080.
- **Use even light**, without glare on the board.
- **Recalibrate from the same views later** without capturing again:
  `python3 calibrate_camera.py --images calibration_images/<date-time>`.
- **Wide-angle lenses:** add `--k3` to fit one more distortion term.
- **A different board:** pass `--cols`, `--rows` (both counted in squares) and `--square-mm`.
- `python3 calibrate_camera.py --help` lists all options.

### 5. Calibrate the heading

Mount the marker so the top of the printed image faces the bot's front. If it
ends up rotated, correct it here:

1. Run the script and turn the bot to face **North**: towards row 0, the mat
   edge with the column numbers printed along it. The arrow on the mat's
   compass points that way.
2. Read `bearing` in the top line of the window.
3. Set `HEADING_OFFSET_DEG` to minus that value (for example, if it reads 90, set
   `-90`). Restart and check that North now reads about 0.

## Running

```bash
python3 maze_localize.py              # measures the arena at startup
python3 maze_localize.py --mode saved # starts from calibration.npz (instant); still checked
python3 maze_localize.py --headless   # no window; stop with Ctrl+C
```

At startup the script measures the arena from the four corner markers (the
"arena snapshot"). This takes about a second: **keep the arena still**. Then it
tracks the bot. If the arena or camera moves later, it re-measures by itself.

In the window, `q` quits and `c` forces a new arena snapshot.

### The window

| Line | Meaning |
|---|---|
| `TRACKING row 6 col 3 bearing 87 (E) x 65.0 y 121.2 cm` | The state and the bot's position. Other states: `CALIBRATING` (arena snapshot in progress), `ARENA MOVED` (waiting for it to be still), `BOT NOT VISIBLE`, `CAMERA LOST`. |
| `FPS 30.1 proc 5 ms` | Frames per second, and processing time per frame. Low FPS with a small processing time means the camera or USB link is the bottleneck. |
| `exposure 10.0 ms gain 0 mat level 158 (target 110-175)` | What the exposure control is doing. The mat level should settle inside the target range. |
| `corners 0:ok 1:ok 2:ok 3:ok` | Each corner marker: `ok`; `not seen` (covered, fine for a while); `off Npx` (shifted); or snapshot progress such as `5/8`. |

In the picture:
- the yellow grid is the arena as measured (red while it is being re-measured);
- green squares are corner markers found where expected;
- the green outline and arrow are the bot and its heading;
- the grey box is where the script is searching for the bot.

## MQTT messages (for your firmware)

The script publishes to the broker on the same computer (`127.0.0.1:1883`). To
use a different broker, set the environment variable `PACBOT_BROKER=<ip>`. Your
bot connects to the broker using this computer's LAN IP address.

### `localization/status`: check this first

This is JSON, sent about 5 times a second and whenever the state changes. It is
**retained**, so a new subscriber receives the latest status immediately. It is
under 256 bytes, the default packet limit of the PubSubClient Arduino library.

```json
{"state":"tracking","bot_age_ms":0,"corners":4,"fps":30.0,"level":158,"exp_ms":10.0,"gain":0,"moves":0,"reconnects":0}
```

| `state` | Meaning | Position messages sent? |
|---|---|---|
| `tracking` | The bot is visible and tracked. | Yes |
| `bot_lost` | The arena is measured, but the bot isn't visible (covered, or out of view). | No |
| `calibrating` | Measuring the arena (at startup, or after it moved). | No |
| `camera_lost` | No frames from the camera; reconnecting. | No |
| `starting` | Just started. | No |
| `offline` | The script exited or crashed. The broker sends this on the script's behalf (MQTT "last will"). | No |

`bot_age_ms` is the age of the last published position, in milliseconds. The
other fields are diagnostics:

| Field | Meaning |
|---|---|
| `corners` | Corner markers currently confirmed |
| `fps` | Frame rate |
| `level` | Mat brightness |
| `exp_ms`, `gain` | Exposure (ms) and gain |
| `moves` | How many times the arena was seen moving |
| `reconnects` | How many times the camera reconnected |

**Recommended rule for firmware:** act on positions only while `state` is
`tracking`, and stop if no position has arrived for about 300 ms.

### Position messages

These are sent on every frame where the bot is seen (about 30 per second), except
`robot/start_pose`, which is sent every 0.8 s.

| Topic | Format | Example |
|---|---|---|
| `pacman/pose` | JSON: `row`, `col`, `yaw` | `{"row": 6, "col": 3, "yaw": -3.13}` |
| `robot/yaw` | Plain text: compass bearing in degrees | `86.87` |
| `robot/start_pose` | JSON: `x` is the **row**, `y` is the **column**, plus `direction` | `{"x": 6, "y": 3, "direction": 1}` |

Conventions:

- **Cells:** `row` 0–12 counts from the North (top) edge and `col` 0–12 from the
  West (left) edge, matching the numbers printed along the mat's edges.
- **`robot/yaw`** is a compass bearing: 0 = North, 90 = East, 180 = South,
  270 = West, increasing clockwise. It includes `HEADING_OFFSET_DEG`.
- **`direction`** is 0 = North, 1 = East, 2 = South, 3 = West. Near a diagonal it
  keeps its previous value, so it doesn't flicker. Note that this is **not** the
  numbering on the mat's printed compass (E = 0, N = 1, W = 2, S = 3).
- **`yaw`** in `pacman/pose` runs from −180 to 180, with 0 = East, 90 = South and
  −90 = North. It is the marker's raw direction, **without** `HEADING_OFFSET_DEG`.

To watch the messages:

```bash
mosquitto_sub -h localhost -v -t localization/status -t pacman/pose -t 'robot/#'
```

## Making the bot marker

```bash
python3 -c "import cv2; d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); m = cv2.aruco.generateImageMarker(d, 5, 600); cv2.imwrite('bot_marker_id5.png', cv2.copyMakeBorder(m, 150, 150, 150, 150, cv2.BORDER_CONSTANT, value=255))"
```

- Print it so the black square is the size you enter as `BOT_MARKER_SIZE_CM`.
- Keep the white border, at least 1 cm all round: the detector needs it.
- Mount it flat on top of the bot, with the top of the image towards the bot's front.

Bigger is better. On the reference rig a 4.8 cm marker is only about 20 pixels
wide in the picture, which leaves little margin for motion blur and poor light.

## Tips for a reliable setup

- **Keep spare ID-5 markers out of the camera's view.** A second marker with the
  bot's ID and size can be mistaken for the bot.
- **When moving the arena, move it and then let go.** A slow, continuous push can
  make the script re-measure several times in a row, and positions pause meanwhile.
- **Watch the East edge (the column-12 side).** It has only about 1.5 cm of white
  outside the grid. On a dark floor with a steep camera angle, corner markers 1
  and 2 on that side may be unreadable. A light floor, or a strip of white paper
  along that edge, fixes it. With one corner marker unreadable the script still
  works, using the other three after a few seconds.
- **Avoid strong glare** on the mat and the bot marker, and shadows across the corner markers.
- **Plug the camera straight into the computer with a good USB cable.** A marginal
  cable shows up as the camera dropping out (`journalctl -k` reports
  `USB disconnect` or `-71`).

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Camera ... not available` in the log | Wrong `VIDEO_SOURCE`, the camera is unplugged, or another program has it open. |
| Stuck on `CALIBRATING` | A corner marker isn't visible, or the arena keeps moving. The `corners` line shows which. |
| `BOT NOT VISIBLE` while the bot is in view | Wrong `BOT_ID` or `BOT_MARKER_SIZE_CM`; the marker is too small or blurred; or glare. |
| The bot's cell is wrong near the edges | `BOT_MARKER_HEIGHT_CM` or the lens calibration is wrong. |
| Headings rotated by 90° or 180° | `HEADING_OFFSET_DEG` (step 5). |
| Picture black or white, exposure never settles | The camera doesn't use these exposure units: set `AUTO_EXPOSURE_CONTROL = False`. |
| Warning `Camera gave 1280x720, not 1920x1080` | The camera can't do 1080p. Positions will be wrong until you recalibrate at its resolution. |
| `Lens calibration: built-in values -- ... was made at ...` in the log | The calibration was made at another resolution. Run `calibrate_camera.py` again. |
| `calibrate_camera.py` says `Board too far` | The board is too small in the picture, typically because it's lying on the mat under a camera that's already mounted overhead. Hold the board up under the camera, 40–120 cm from it, or calibrate before mounting the camera. |
| `calibrate_camera.py` says `Board not found` | Show the whole board, closer than about 1 m, in even light. |
| Calibration error above 1 px | The board isn't flat, or it moved during the capture. Glue it to stiffer card and calibrate again. |
| No MQTT messages | The broker isn't running: `systemctl status mosquitto`. |
| The bot can't connect to the broker | See the Mosquitto settings under [Installation](#installation). |

## Current limitations

- Linux only.
- Settings live in the code, so each setup needs the edits above. The lens
  calibration is the exception: `calibrate_camera.py` sets it.
- The exposure control assumes UVC webcam units (see step 3).
- Only one bot is tracked, and a second marker with the same ID can confuse it.

How it works internally is described in the docstring at the top of `maze_localize.py`.
