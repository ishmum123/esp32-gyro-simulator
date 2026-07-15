"""Live attitude visualiser: reads GY-521/MPU6050 serial telemetry, runs a
complementary filter, and renders the MuJoCo quad model at the estimated
orientation in a pygame window.

Serial format (PLOTTER=0, human-readable, as flashed in firmware/imu_test/)::

    <7spaces>-0.01<7s>0.10<7s>0.02   |<7s>2.492<7s>0.538<7s>9.863   |<8s>3.12<9s>-14.16
    i.e. three '|'-separated groups: gyro roll/pitch/yaw deg/s, accel ax/ay/az m/s^2,
         accel-only tilt (columns 7-8, ignored here).

PLOTTER=1 CSV (8 floats, space-separated, same first 6 fields) is also
accepted and auto-detected by the absence of '|'.

Non-data lines ([scan]/[init]/[cal]/headers/blank) are silently skipped.

Attitude estimation uses the complementary filter in attitude.py. Yaw is
gyro-integrated only (drifts -- expected; press 'R' to re-zero).

Run the live window::
    python viewer/imu_viewer.py [--port /dev/cu.usbmodemXXX]

Probe N seconds of data without a window (quick sanity)::
    python viewer/imu_viewer.py --probe 3

Headless self-test (no device, no window)::
    python viewer/imu_viewer.py --selftest
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
from typing import Optional, Tuple

# attitude.py lives next to this file.
_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from attitude import AttitudeFilter  # noqa: E402

# ---------------------------------------------------------------------------
# Defaults.
# ---------------------------------------------------------------------------
DEFAULT_PORT = "/dev/cu.usbmodem101"
DEFAULT_BAUD = 115200

WINDOW_W, WINDOW_H = 900, 600
RENDER_FPS = 30          # window refresh rate (Hz)
HOVER_Z = 1.5            # fixed display altitude (m)
RECONNECT_INTERVAL = 2.0  # seconds between serial reconnect attempts

_XML_PATH = os.path.join(_HERE, "quad.xml")


# ===========================================================================
# Serial telemetry parser
# ===========================================================================

def parse_line(line: str) -> Optional[Tuple[float, float, float, float, float, float]]:
    """Parse one serial line into (groll, gpitch, gyaw, ax, ay, az) in SI units.

    gyro in rad/s (sketch emits deg/s); accel in m/s^2.
    Returns None for any non-data line (headers, [scan]/[init]/[cal] tags, blanks).
    Never raises.
    """
    try:
        stripped = line.strip()
        if not stripped:
            return None
        # Skip diagnostic/status lines.
        if stripped.startswith('[') or stripped.startswith('=') or stripped.startswith('#'):
            return None
        # Skip header lines containing alphabetic words (units, labels).
        if any(c.isalpha() for c in stripped):
            return None

        DEG2RAD = math.pi / 180.0

        if '|' in stripped:
            # PLOTTER=0 human-readable: three '|'-separated groups.
            groups = stripped.split('|')
            if len(groups) < 2:
                return None
            gyro_parts = groups[0].split()
            accel_parts = groups[1].split()
            if len(gyro_parts) < 3 or len(accel_parts) < 3:
                return None
            groll  = float(gyro_parts[0])  * DEG2RAD
            gpitch = float(gyro_parts[1])  * DEG2RAD
            gyaw   = float(gyro_parts[2])  * DEG2RAD
            ax     = float(accel_parts[0])
            ay     = float(accel_parts[1])
            az     = float(accel_parts[2])
        else:
            # PLOTTER=1 CSV: 8 space-separated floats; first 6 are gyro deg/s +
            # accel m/s^2 (same order as PLOTTER=0).
            parts = stripped.split()
            if len(parts) < 6:
                return None
            groll  = float(parts[0]) * DEG2RAD
            gpitch = float(parts[1]) * DEG2RAD
            gyaw   = float(parts[2]) * DEG2RAD
            ax     = float(parts[3])
            ay     = float(parts[4])
            az     = float(parts[5])

        return (groll, gpitch, gyaw, ax, ay, az)
    except (ValueError, IndexError):
        return None


# ===========================================================================
# Serial reader thread
# ===========================================================================

class SerialReader:
    """Background thread that reads the serial port and publishes the latest
    parsed sample.  The main (render) loop polls ``latest()``."""

    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.baud = baud
        self._lock = threading.Lock()
        self._sample: Optional[Tuple[float, float, float, float, float, float]] = None
        self._connected = False
        self._thread = threading.Thread(target=self._run, daemon=True, name="serial-reader")

    def start(self) -> None:
        self._thread.start()

    def latest(self) -> Optional[Tuple[float, float, float, float, float, float]]:
        """Return the most recently parsed sample, or None if none yet / disconnected."""
        with self._lock:
            s = self._sample
            self._sample = None  # consume once
        return s

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    def _run(self) -> None:
        import serial
        while True:
            try:
                with serial.Serial(self.port, self.baud, timeout=1.0) as ser:
                    with self._lock:
                        self._connected = True
                    print(f"[serial] connected to {self.port} @ {self.baud}")
                    while True:
                        raw = ser.readline()
                        if not raw:
                            continue
                        try:
                            line = raw.decode("ascii", errors="replace")
                        except Exception:
                            continue
                        sample = parse_line(line)
                        if sample is not None:
                            with self._lock:
                                self._sample = sample
            except Exception as exc:
                with self._lock:
                    self._connected = False
                print(f"[serial] disconnected ({exc}); retrying in {RECONNECT_INTERVAL:.0f}s")
                time.sleep(RECONNECT_INTERVAL)


# ===========================================================================
# Euler -> quaternion helper (ZYX: yaw -> pitch -> roll, body convention)
# ===========================================================================

def euler_to_quat(roll: float, pitch: float, yaw: float
                  ) -> Tuple[float, float, float, float]:
    """Return (w, x, y, z) for the ZYX intrinsic rotation roll/pitch/yaw (rad).

    Matches quad.xml body convention: x = forward, y = left, z = up;
    roll about x, pitch about y, yaw about z.
    """
    cr, sr = math.cos(roll * 0.5),  math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5),   math.sin(yaw * 0.5)
    # ZYX composition: q = qz * qy * qx
    w =  cr * cp * cy + sr * sp * sy
    x =  sr * cp * cy - cr * sp * sy
    y =  cr * sp * cy + sr * cp * sy
    z =  cr * cp * sy - sr * sp * cy
    return (w, x, y, z)


# ===========================================================================
# Window (main thread)
# ===========================================================================

def run_window(reader: SerialReader) -> int:
    import pygame
    import mujoco

    model = mujoco.MjModel.from_xml_path(_XML_PATH)
    data  = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, WINDOW_H, WINDOW_W)

    # Resolve the free-joint qpos slice: [x, y, z, w, qx, qy, qz].
    _jnt_id    = model.body("drone").jntadr[0]
    _qpos_adr  = model.jnt_qposadr[_jnt_id]

    # Fixed world-frame camera.
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.0, 0.0, HOVER_Z]
    cam.distance = 1.2
    cam.azimuth = 0.0
    cam.elevation = -20.0

    def _set_pose(roll: float, pitch: float, yaw: float) -> None:
        data.qpos[_qpos_adr:_qpos_adr + 3] = [0.0, 0.0, HOVER_Z]
        w, x, y, z = euler_to_quat(roll, pitch, yaw)
        data.qpos[_qpos_adr + 3] = w
        data.qpos[_qpos_adr + 4] = x
        data.qpos[_qpos_adr + 5] = y
        data.qpos[_qpos_adr + 6] = z
        mujoco.mj_forward(model, data)

    pygame.init()
    screen = pygame.display.set_mode((WINDOW_W, WINDOW_H))
    pygame.display.set_caption("IMU attitude viewer -- press R to re-zero yaw")
    clock_pg = pygame.time.Clock()
    font = pygame.font.SysFont("menlo", 18)

    filt = AttitudeFilter()

    t_last: Optional[float] = None
    sample_count = 0
    sample_rate = 0.0
    rate_window_start = time.monotonic()
    rate_window_count = 0

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_r:
                    filt.yaw = 0.0
                    print("[imu_viewer] yaw re-zeroed")

        sample = reader.latest()
        if sample is not None:
            groll, gpitch, gyaw, ax, ay, az = sample
            now = time.monotonic()
            if t_last is not None:
                dt = now - t_last
                filt.update((groll, gpitch, gyaw), (ax, ay, az), dt)
            t_last = now
            sample_count += 1
            rate_window_count += 1

        now_m = time.monotonic()
        elapsed = now_m - rate_window_start
        if elapsed >= 1.0:
            sample_rate = rate_window_count / elapsed
            rate_window_count = 0
            rate_window_start = now_m

        roll_deg  = math.degrees(filt.roll)
        pitch_deg = math.degrees(filt.pitch)
        yaw_deg   = math.degrees(filt.yaw)

        _set_pose(filt.roll, filt.pitch, filt.yaw)

        if reader.connected:
            renderer.update_scene(data, camera=cam)
            frame = renderer.render()
            surf = pygame.surfarray.make_surface(frame.swapaxes(0, 1))
            screen.blit(surf, (0, 0))
        else:
            screen.fill((30, 30, 30))

        conn_str = f"serial: {reader.port}" if reader.connected else "NO DATA (reconnecting...)"
        lines = [
            conn_str,
            f"roll  {roll_deg:+7.2f} deg",
            f"pitch {pitch_deg:+7.2f} deg",
            f"yaw   {yaw_deg:+7.2f} deg  (gyro-integrated, drifts)",
            f"rate  {sample_rate:5.1f} Hz",
            f"samples {sample_count}",
            "R = re-zero yaw   ESC = quit",
        ]
        for i, text in enumerate(lines):
            shadow = font.render(text, True, (0, 0, 0))
            label  = font.render(text, True, (255, 255, 255))
            screen.blit(shadow, (11, 11 + i * 22))
            screen.blit(label,  (10, 10 + i * 22))

        pygame.display.flip()
        clock_pg.tick(RENDER_FPS)

    renderer.close()
    pygame.quit()
    return 0


# ===========================================================================
# --probe mode: read N seconds from serial, no window, print summary
# ===========================================================================

def run_probe(port: str, baud: int, seconds: float) -> int:
    import serial

    filt = AttitudeFilter()
    t_last: Optional[float] = None
    parsed = 0
    deadline = time.monotonic() + seconds

    print(f"[probe] reading {port} @ {baud} for {seconds:.0f}s ...")
    try:
        with serial.Serial(port, baud, timeout=1.0) as ser:
            while time.monotonic() < deadline:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace")
                sample = parse_line(line)
                if sample is None:
                    continue
                groll, gpitch, gyaw, ax, ay, az = sample
                now = time.monotonic()
                if t_last is not None:
                    dt = now - t_last
                    filt.update((groll, gpitch, gyaw), (ax, ay, az), dt)
                t_last = now
                parsed += 1
    except Exception as exc:
        print(f"[probe] serial error: {exc}")
        return 1

    print(f"[probe] parsed samples : {parsed}")
    print(f"[probe] final roll     : {math.degrees(filt.roll):+.2f} deg")
    print(f"[probe] final pitch    : {math.degrees(filt.pitch):+.2f} deg")
    print(f"[probe] final yaw      : {math.degrees(filt.yaw):+.2f} deg  (gyro-integrated)")
    return 0


# ===========================================================================
# --selftest: no serial, no window
# ===========================================================================

def run_selftest() -> int:
    """Feed synthetic telemetry through the parser + filter; assert convergence."""
    DEG2RAD = math.pi / 180.0
    results = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        results.append(bool(ok))
        tag = "PASS" if ok else "FAIL"
        print(f"  [{tag}] {name}{'  ' + detail if detail else ''}")

    # ------------------------------------------------------------------
    # 1. Parser tests
    # ------------------------------------------------------------------
    check("skip blank", parse_line("") is None)
    check("skip header ===", parse_line("==========") is None)
    check("skip [scan]", parse_line("[scan] I2C bus scan...") is None)
    check("skip [init]", parse_line("[init] MPU6050 OK.") is None)
    check("skip [cal]", parse_line("[cal]  Keep the board FLAT") is None)
    check("skip column header", parse_line("  roll   pitch   yaw    |   ax     ay     az") is None)
    check("skip dashes", parse_line("  --------  --------") is None)
    check("skip PLOTTER=1 header", parse_line("# roll_deg/s pitch_deg/s yaw_deg/s") is None)

    p0_line = "    -0.01    0.10    0.02   |  2.492   0.538   9.863   |    3.12   -14.16"
    s = parse_line(p0_line)
    check("PLOTTER=0 parse returns tuple", s is not None)
    if s is not None:
        groll, gpitch, gyaw, ax, ay, az = s
        check("PLOTTER=0 gyro converted to rad/s",
              abs(groll - (-0.01 * DEG2RAD)) < 1e-6,
              f"groll={groll:.6f} want={-0.01*DEG2RAD:.6f}")
        check("PLOTTER=0 accel pass-through m/s^2",
              abs(ax - 2.492) < 1e-4 and abs(ay - 0.538) < 1e-4 and abs(az - 9.863) < 1e-4,
              f"ax={ax} ay={ay} az={az}")

    p1_line = "-0.01 0.10 0.02 2.4920 0.5380 9.8630 3.12 -14.16"
    s1 = parse_line(p1_line)
    check("PLOTTER=1 parse returns tuple", s1 is not None)
    if s1 is not None:
        groll1, gpitch1, gyaw1, ax1, ay1, az1 = s1
        check("PLOTTER=1 gyro rad/s conversion",
              abs(groll1 - (-0.01 * DEG2RAD)) < 1e-6,
              f"groll1={groll1:.6f}")
        check("PLOTTER=1 accel pass-through",
              abs(ax1 - 2.492) < 1e-3,
              f"ax1={ax1}")

    garbage_lines = [
        "not a number",
        "1.0",
        "|||||",
        "abc def ghi | jkl mno pqr",
    ]
    garbage_ok = all(parse_line(g) is None for g in garbage_lines)
    check("garbage lines all -> None", garbage_ok)

    # ------------------------------------------------------------------
    # 2. Parser bulk count test
    # ------------------------------------------------------------------
    lines_mixed = (
        ["=========="] * 3
        + ["[scan] ACK at 0x68"] * 2
        + [p0_line] * 50
        + ["  --------  --------"] * 5
        + [p1_line] * 50
        + [""] * 5
    )
    total = len(lines_mixed)
    parsed_count = sum(1 for ln in lines_mixed if parse_line(ln) is not None)
    check("bulk: 100 data lines parsed, rest skipped",
          parsed_count == 100,
          f"parsed={parsed_count} total={total}")

    # ------------------------------------------------------------------
    # 3. Complementary filter convergence
    # ------------------------------------------------------------------
    ROLL_TRUE  = 20.0
    PITCH_TRUE = 10.0
    roll_r  = math.radians(ROLL_TRUE)
    pitch_r = math.radians(PITCH_TRUE)
    g = 9.81
    ax_syn = -g * math.sin(pitch_r)
    ay_syn =  g * math.sin(roll_r)  * math.cos(pitch_r)
    az_syn =  g * math.cos(roll_r)  * math.cos(pitch_r)

    filt = AttitudeFilter()
    dt_syn = 1.0 / 20.0
    n_steps = 100
    for _ in range(n_steps):
        filt.update((0.0, 0.0, 0.0), (ax_syn, ay_syn, az_syn), dt_syn)

    roll_est_deg  = math.degrees(filt.roll)
    pitch_est_deg = math.degrees(filt.pitch)

    TOLERANCE_DEG = 3.0
    check("filter roll converges to 20 deg within tolerance",
          abs(roll_est_deg - ROLL_TRUE) < TOLERANCE_DEG,
          f"estimated={roll_est_deg:.2f} deg, true={ROLL_TRUE:.2f} deg")
    check("filter pitch converges to 10 deg within tolerance",
          abs(pitch_est_deg - PITCH_TRUE) < TOLERANCE_DEG,
          f"estimated={pitch_est_deg:.2f} deg, true={PITCH_TRUE:.2f} deg")

    # ------------------------------------------------------------------
    # 4. euler_to_quat smoke test: round-trip via MuJoCo
    # ------------------------------------------------------------------
    import mujoco

    model_st = mujoco.MjModel.from_xml_path(_XML_PATH)
    data_st  = mujoco.MjData(model_st)
    _jnt_id   = model_st.body("drone").jntadr[0]
    _qpos_adr = model_st.jnt_qposadr[_jnt_id]

    test_roll, test_pitch, test_yaw = 0.3, -0.2, 0.5
    w, x, y, z = euler_to_quat(test_roll, test_pitch, test_yaw)
    data_st.qpos[_qpos_adr:_qpos_adr + 3] = [0.0, 0.0, HOVER_Z]
    data_st.qpos[_qpos_adr + 3] = w
    data_st.qpos[_qpos_adr + 4] = x
    data_st.qpos[_qpos_adr + 5] = y
    data_st.qpos[_qpos_adr + 6] = z
    mujoco.mj_forward(model_st, data_st)

    qw, qx, qy, qz = (float(data_st.qpos[_qpos_adr + 3]),
                      float(data_st.qpos[_qpos_adr + 4]),
                      float(data_st.qpos[_qpos_adr + 5]),
                      float(data_st.qpos[_qpos_adr + 6]))
    rb = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pb = math.asin(sinp)
    check("euler_to_quat roll round-trip",
          abs(rb - test_roll) < 1e-5,
          f"back={math.degrees(rb):.4f} want={math.degrees(test_roll):.4f}")
    check("euler_to_quat pitch round-trip",
          abs(pb - test_pitch) < 1e-5,
          f"back={math.degrees(pb):.4f} want={math.degrees(test_pitch):.4f}")

    # ------------------------------------------------------------------
    ok = all(results)
    print(f"\nIMU_VIEWER SELFTEST {'PASS' if ok else 'FAIL'} "
          f"({sum(results)}/{len(results)} checks)")
    return 0 if ok else 1


# ===========================================================================
# Entry point
# ===========================================================================

def main() -> int:
    parser = argparse.ArgumentParser(
        description="Live IMU attitude viewer: serial telemetry -> MuJoCo quad display")
    parser.add_argument("--port", default=DEFAULT_PORT,
                        help=f"serial port (default {DEFAULT_PORT})")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                        help=f"baud rate (default {DEFAULT_BAUD})")
    parser.add_argument("--selftest", action="store_true",
                        help="run headless parser+filter test and exit")
    parser.add_argument("--probe", type=float, metavar="SECONDS",
                        help="read N seconds from serial, print summary, exit (no window)")
    args = parser.parse_args()

    if args.selftest:
        return run_selftest()

    if args.probe is not None:
        return run_probe(args.port, args.baud, args.probe)

    # Live window.
    reader = SerialReader(args.port, args.baud)
    reader.start()
    print(f"[imu_viewer] connecting to {args.port} @ {args.baud}...")
    print("[imu_viewer] press R in window to re-zero yaw, ESC to quit")
    return run_window(reader)


if __name__ == "__main__":
    sys.exit(main())
