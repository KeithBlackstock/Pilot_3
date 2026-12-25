"""Flight-controller control for the dashboard: live leveler config,
"save as firmware defaults", and compile + flash.

Config lives in the firmware's `g_attitude_config` (RAM, see
firmware/src/attitude_level.hpp). Its address is looked up by symbol name in
the built ELF, so it stays correct when the layout changes. Live writes are
volatile: a reset restores the firmware's compiled-in defaults.

Everything except flash() is transport-agnostic: the functions take any link
with read_words(addr, n)/write_word(addr, word) -- OcdLink (OpenOCD telnet,
in this file) or pilot3_tcp_link.TcpLink (ESP-01S WiFi). flash() needs
OpenOCD by definition.
"""
import re
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE = ROOT / "firmware"
ELF = FIRMWARE / "build" / "pilot3_fw.elf"
HEADER = FIRMWARE / "src" / "attitude_level.hpp"
NM = Path(r"C:\Program Files (x86)\GNU Arm Embedded Toolchain\10 2021.10\bin\arm-none-eabi-nm.exe")

# Field order/limits mirror attitude_level::Config and its sanitizer.
FIELDS = ("pitch_kp", "roll_kp", "pitch_ka", "roll_ka", "pitch_ff", "roll_ff",
          "pitch_sign", "roll_sign", "max_pitch_deg", "max_roll_deg", "deadband_us",
          "max_output_us", "trim_pitch_deg", "trim_pitch_us",
          "s1_up_pwm_us", "s1_up_deg", "s1_neutral_pwm_us", "s1_neutral_deg",
          "s1_down_pwm_us", "s1_down_deg", "s4_up_pwm_us", "s4_up_deg",
          "s4_neutral_pwm_us", "s4_neutral_deg", "s4_down_pwm_us", "s4_down_deg")
LIMITS = {
    "pitch_kp": (0.0, 20.0), "roll_kp": (0.0, 20.0),
    "pitch_ka": (0.0, 0.1), "roll_ka": (0.0, 0.1),
    "pitch_ff": (0.0, 1.0), "roll_ff": (0.0, 1.0),
    "pitch_sign": (-1.0, 1.0), "roll_sign": (-1.0, 1.0),
    "max_pitch_deg": (0.0, 60.0), "max_roll_deg": (0.0, 60.0),
    "deadband_us": (0.0, 200.0), "max_output_us": (0.0, 500.0),
    "trim_pitch_deg": (-60.0, 60.0), "trim_pitch_us": (-200.0, 200.0),
    "s1_up_pwm_us": (0.0, 2100.0), "s1_up_deg": (-90.0, 90.0),
    "s1_neutral_pwm_us": (0.0, 2100.0), "s1_neutral_deg": (-90.0, 90.0),
    "s1_down_pwm_us": (0.0, 2100.0), "s1_down_deg": (-90.0, 90.0),
    "s4_up_pwm_us": (0.0, 2100.0), "s4_up_deg": (-90.0, 90.0),
    "s4_neutral_pwm_us": (0.0, 2100.0), "s4_neutral_deg": (-90.0, 90.0),
    "s4_down_pwm_us": (0.0, 2100.0), "s4_down_deg": (-90.0, 90.0),
}
RAM_LO, RAM_HI = 0x20000000, 0x2000C000

LINE_RE = re.compile(r"0x[0-9a-fA-F]+:\s+((?:[0-9a-fA-F]{8}\s*)+)")
DEFAULTS_RE = re.compile(
    r"(constexpr Config kDefaults = \{)([^}]*)(\};  // DEFAULTS-LINE)")


class ControlError(Exception):
    pass


def validate(values):
    """Return a clean {field: float} dict or raise ControlError."""
    out = {}
    for name in FIELDS:
        if name not in values:
            raise ControlError(f"missing field {name}")
        try:
            v = float(values[name])
        except (TypeError, ValueError):
            raise ControlError(f"{name}: not a number")
        lo, hi = LIMITS[name]
        if not (v == v) or v < lo or v > hi:  # also rejects NaN
            raise ControlError(f"{name}: {v} outside [{lo}, {hi}]")
        if name.endswith("_sign"):
            v = -1.0 if v < 0 else 1.0
        out[name] = v
    for surface in ("s1", "s4"):
        values = [out[f"{surface}_{point}_{kind}"] for point in ("up", "neutral", "down")
                  for kind in ("pwm_us", "deg")]
        if all(v == 0.0 for v in values):
            continue
        up_pwm, up_deg, neutral_pwm, neutral_deg, down_pwm, down_deg = values
        if min(up_pwm, neutral_pwm, down_pwm) < 900.0:
            raise ControlError(f"{surface}: calibrated PWM references must be 900-2100 us, or all zero")
        if not ((up_pwm < neutral_pwm < down_pwm) or (down_pwm < neutral_pwm < up_pwm)):
            raise ControlError(f"{surface}: neutral PWM must lie strictly between full-up and full-down")
        if not up_deg > neutral_deg > down_deg:
            raise ControlError(f"{surface}: angles must be full-up > neutral > full-down (signed degrees)")
    return out


def symbol_address(name):
    """Address of a RAM symbol in the current ELF."""
    if not ELF.exists():
        raise ControlError("no firmware build yet -- compile first")
    res = subprocess.run([str(NM), str(ELF)], capture_output=True, text=True, timeout=20)
    for line in res.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            addr = int(parts[0], 16)
            if not RAM_LO <= addr < RAM_HI:
                raise ControlError(f"{name} at unexpected address 0x{addr:08x}")
            return addr
    raise ControlError(f"{name} not found in ELF (firmware too old?)")


def config_address():
    """Address of g_attitude_config in the current ELF."""
    return symbol_address("g_attitude_config")


class OcdLink:
    """Own telnet connection to the running OpenOCD, separate from the
    telemetry poller's. All calls hold a lock."""

    PROMPT = b"> "

    def __init__(self, host, port):
        self.host, self.port = host, port
        self._lock = threading.Lock()
        self._sock = None

    def _connect(self):
        try:
            self._sock = socket.create_connection((self.host, self.port), timeout=5)
        except OSError:
            self._sock = None
            raise ControlError(
                f"OpenOCD telnet unreachable at {self.host}:{self.port} -- "
                "start it with pilot3.bat")
        self._read_until_prompt(2.0)

    def _read_until_prompt(self, timeout):
        sock = self._sock
        data = b""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            sock.settimeout(max(0.05, min(0.5, deadline - time.monotonic())))
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                if data.endswith(self.PROMPT):
                    break
                continue
            if not chunk:
                raise ControlError("OpenOCD closed the telnet connection")
            data += chunk
            if data.endswith(self.PROMPT) or data.endswith(b"\xfb\x01"):
                break
        return data.decode(errors="replace")

    def command(self, cmd, timeout=2.0):
        with self._lock:
            if self._sock is None:
                self._connect()
            try:
                self._sock.settimeout(0.05)
                try:
                    while self._sock.recv(4096):
                        pass
                except socket.timeout:
                    pass
                self._sock.sendall((cmd + "\n").encode())
                return self._read_until_prompt(timeout)
            except (OSError, ControlError):
                try:
                    self._sock.close()
                except OSError:
                    pass
                self._sock = None
                raise

    # ---- word-level primitives ----
    # Same contract as pilot3_tcp_link.TcpLink: every config function
    # below is written against these two, so it runs identically over SWD
    # (OpenOCD) or a wireless link. flash() is the only method that genuinely
    # needs OpenOCD.

    def read_words(self, addr, n):
        """Read n 32-bit words at addr via mdw."""
        out = self.command(f"mdw 0x{addr:08x} {n}")
        words = []
        for line in LINE_RE.findall(out):
            words += [int(w, 16) for w in line.split()]
        if len(words) < n:
            raise ControlError(f"mdw returned {len(words)} words: {out.strip()!r}")
        return words[:n]

    def write_word(self, addr, word):
        """Write one 32-bit word via mww."""
        self.command(f"mww 0x{addr:08x} 0x{word:08x}")

    def flash(self):
        elf = str(ELF).replace("\\", "/")  # OpenOCD runs Tcl: backslashes corrupt
        out = self.command(f'program "{elf}" verify reset', timeout=90.0)
        if "Verified OK" not in out:
            raise ControlError("flash did not verify:\n" + out.strip()[-600:])
        return out


# ---- config (transport-agnostic) ----
# These take the link explicitly (OcdLink or pilot3_tcp_link.TcpLink --
# anything with read_words/write_word), like the mag-cal functions below.

def read_config(link):
    """Read g_attitude_config as a {field: float} dict."""
    addr = config_address()
    vals = struct.unpack(f"<{len(FIELDS)}f",
                         struct.pack(f"<{len(FIELDS)}I", *link.read_words(addr, len(FIELDS))))
    return {n: round(v, 6) for n, v in zip(FIELDS, vals)}


def write_config(link, values):
    """Write the leveler config and verify the readback. Returns the values
    as actually read back."""
    values = validate(values)
    addr = config_address()
    for i, name in enumerate(FIELDS):
        word = struct.unpack("<I", struct.pack("<f", values[name]))[0]
        link.write_word(addr + 4 * i, word)
    back = read_config(link)
    for name in FIELDS:
        if abs(back[name] - values[name]) > 1e-4:
            raise ControlError(f"{name} read back {back[name]} (wrote {values[name]})")
    return back


def write_baro_ref(link, pressure_pa):
    """Set the firmware's ground-zero pressure (Pa); altitude reads 0 m at it."""
    if not (30000.0 <= pressure_pa <= 110000.0):
        raise ControlError(f"baro reference {pressure_pa:.0f} Pa outside [30000, 110000]")
    addr = symbol_address("g_baro_ref_pa")
    word = struct.unpack("<I", struct.pack("<f", pressure_pa))[0]
    link.write_word(addr, word)
    if link.read_words(addr, 1)[0] != word:
        raise ControlError("baro reference read back wrong")


def read_defaults():
    """Read the saved kDefaults values from attitude_level.hpp."""
    with open(HEADER, encoding="utf-8", newline="") as f:
        text = f.read()
    match = DEFAULTS_RE.search(text)
    if match is None:
        raise ControlError("could not find the DEFAULTS-LINE in attitude_level.hpp")
    items = [item.strip() for item in match.group(2).split(",")]
    if len(items) != len(FIELDS):
        raise ControlError(f"expected {len(FIELDS)} default values, found {len(items)}")
    try:
        values = [float(item[:-1] if item.endswith(("f", "F")) else item)
                  for item in items]
    except ValueError:
        raise ControlError("could not parse kDefaults in attitude_level.hpp")
    return validate(dict(zip(FIELDS, values)))


def save_defaults(values):
    """Rewrite the kDefaults line in attitude_level.hpp so the next build
    boots with these values."""
    values = validate(values)
    with open(HEADER, encoding="utf-8", newline="") as f:  # newline="": keep the file's line endings
        text = f.read()
    items = ", ".join(_cfloat(values[n]) for n in FIELDS)
    new, n = DEFAULTS_RE.subn(lambda m: f"{m.group(1)}{items}{m.group(3)}", text)
    if n != 1:
        raise ControlError("could not find the DEFAULTS-LINE in attitude_level.hpp")
    with open(HEADER, "w", encoding="utf-8", newline="") as f:
        f.write(new)


def write_waypoints(points):
    """Generate firmware/src/waypoints.hpp from [[lat, lon], ...] (degrees) so
    the next build boots with the route loaded. An empty list means no route
    (PATH stays disabled)."""
    if not isinstance(points, list) or len(points) > 16:
        raise ControlError("waypoints: expected a list of at most 16 points")
    rows = []
    for p in points:
        try:
            lat, lon = float(p[0]), float(p[1])
        except (TypeError, ValueError, IndexError):
            raise ControlError(f"bad waypoint {p!r}")
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):  # also rejects NaN
            raise ControlError(f"waypoint out of range: {lat}, {lon}")
        rows.append(f"    {{{round(lat * 1e7)}, {round(lon * 1e7)}}},")
    body = "\n".join(rows) if rows else "    {0, 0},  // placeholder (empty arrays are illegal)"
    text = (
        "// GENERATED by the dashboard's Compile & Flash from the Waypoints map -- do not edit.\n"
        "#pragma once\n"
        "#include <cstdint>\n"
        '#include "path_mode.hpp"\n'
        "\n"
        f"constexpr uint32_t kRouteCount = {len(rows)};\n"
        "constexpr path_mode::Waypoint kRoute[] = {\n"
        f"{body}\n"
        "};\n"
    )
    with open(FIRMWARE / "src" / "waypoints.hpp", "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def read_waypoints(link):
    """Read the route out of g_path_config (RAM) as [[lat, lon], ...] degrees
    -- what PATH would fly right now. Layout mirrors path_mode::Config:
    count (u32), k_path_p, capture_radius_m, declination_deg, then wp[16] of
    (lat_e7, lon_e7) int32 pairs."""
    addr = symbol_address("g_path_config")
    n_words = 4 + 2 * 16  # header + kMaxWaypoints pairs
    words = link.read_words(addr, n_words)
    count = min(words[0], 16)
    ints = struct.unpack(f"<{2 * 16}i", struct.pack(f"<{2 * 16}I", *words[4:]))
    return [[ints[2 * i] / 1e7, ints[2 * i + 1] / 1e7] for i in range(count)]


def push_waypoints(link, points):
    """Write a route into g_path_config (RAM) over the live link -- PATH
    flies it immediately, with no rebuild or reflash. Volatile: lost on
    reboot/reset (Compile & Flash bakes a route in permanently; this is the
    field-planning path). Returns the route as actually read back."""
    if not isinstance(points, list) or len(points) > 16:
        raise ControlError("waypoints: expected a list of at most 16 points")
    pairs = []
    for p in points:
        try:
            lat, lon = float(p[0]), float(p[1])
        except (TypeError, ValueError, IndexError):
            raise ControlError(f"bad waypoint {p!r}")
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):  # also rejects NaN
            raise ControlError(f"waypoint out of range: {lat}, {lon}")
        pairs.append((round(lat * 1e7), round(lon * 1e7)))
    pairs += [(0, 0)] * (16 - len(pairs))
    addr = symbol_address("g_path_config")
    # Array first, count LAST: PATH re-reads the config every loop tick, and
    # this order means it never sees a new count pointing at a half-written
    # array. The header tunables (k_path_p, capture radius, declination, and
    # the fields after the array) are untouched.
    for i, (lat_e7, lon_e7) in enumerate(pairs):
        link.write_word(addr + 16 + 8 * i,
                        struct.unpack("<I", struct.pack("<i", lat_e7))[0])
        link.write_word(addr + 20 + 8 * i,
                        struct.unpack("<I", struct.pack("<i", lon_e7))[0])
    link.write_word(addr, len(points))
    back = read_waypoints(link)
    back_e7 = [(round(b[0] * 1e7), round(b[1] * 1e7)) for b in back]
    if back_e7 != pairs[:len(points)]:
        raise ControlError("route read back wrong after push")
    return back


def _cfloat(v):
    s = f"{v:.6g}"
    if not any(c in s for c in ".eE"):
        s += ".0"
    return s + "f"


def build():
    """Run firmware/build.bat. Returns (ok, log)."""
    try:
        res = subprocess.run(["cmd", "/c", str(FIRMWARE / "build.bat")], cwd=str(FIRMWARE),
                             capture_output=True, text=True, timeout=300)
    except subprocess.TimeoutExpired:
        return False, "build timed out"
    log = (res.stdout + res.stderr).strip()
    return res.returncode == 0, log


# ---- magnetometer calibration + PATH declination ----
# Field order/limits mirror qmc5883::Cal (qmc5883.hpp) and the firmware's
# per-sample sanitizer (qmc5883.cpp). These take the OcdLink explicitly;
# the methods above predate the compass.
import math as _math

MAG_CAL_FIELDS = ("off_x", "off_y", "off_z", "scale_x", "scale_y")
MAG_CAL_LIMITS = {"off_x": (-8000.0, 8000.0), "off_y": (-8000.0, 8000.0),
                  "off_z": (-8000.0, 8000.0), "scale_x": (0.1, 10.0), "scale_y": (0.1, 10.0)}
MAGCAL_HEADER = FIRMWARE / "src" / "qmc5883.hpp"
MAGCAL_RE = re.compile(
    r"(constexpr Cal kCalDefaults = \{)[^}]*(\};  // MAGCAL-DEFAULTS-LINE)")
# PATH's heading-offset default lives in main.cpp's g_path_config initializer
# (marked line, same rewrite pattern as the other defaults).
MAIN_CPP = FIRMWARE / "src" / "main.cpp"
PATH_DECL_RE = re.compile(
    r"(volatile path_mode::Config g_path_config = \{[^,]+,[^,]+,[^,]+, )[-+0-9.eEf]+"
    r"(, \{\}, [^}]+\};  // PATH-DEFAULTS-LINE)")
# Byte offset of declination_deg in path_mode::Config: uint32 count, float
# k_path_p, float capture_radius_m come first. (Fields appended after the
# waypoint array -- abort_deadband_us, tip_bank_deg -- don't affect this
# offset.)
PATH_DECL_BYTE_OFFSET = 12


def validate_mag_cal(values):
    """Return a clean {field: float} dict or raise ControlError."""
    out = {}
    for name in MAG_CAL_FIELDS:
        if name not in values:
            raise ControlError(f"missing field {name}")
        try:
            v = float(values[name])
        except (TypeError, ValueError):
            raise ControlError(f"{name}: not a number")
        lo, hi = MAG_CAL_LIMITS[name]
        if name.startswith("scale"):
            # Scales may be negative (mirrored-module correction); the
            # limits bound the magnitude.
            if not (v == v) or not (lo <= abs(v) <= hi):  # also rejects NaN
                raise ControlError(f"{name}: |{v}| outside [{lo}, {hi}]")
        elif not (v == v) or v < lo or v > hi:  # also rejects NaN
            raise ControlError(f"{name}: {v} outside [{lo}, {hi}]")
        out[name] = v
    return out


def read_mag_cal(link):
    addr = symbol_address("g_mag_cal")
    words = link.read_words(addr, len(MAG_CAL_FIELDS))
    vals = struct.unpack(f"<{len(MAG_CAL_FIELDS)}f",
                         struct.pack(f"<{len(MAG_CAL_FIELDS)}I", *words))
    return {n: round(v, 6) for n, v in zip(MAG_CAL_FIELDS, vals)}


def write_mag_cal(link, values):
    """Write the 5 calibration floats to g_mag_cal and verify the readback."""
    values = validate_mag_cal(values)
    addr = symbol_address("g_mag_cal")
    for i, name in enumerate(MAG_CAL_FIELDS):
        word = struct.unpack("<I", struct.pack("<f", values[name]))[0]
        link.write_word(addr + 4 * i, word)
    back = read_mag_cal(link)
    for name in MAG_CAL_FIELDS:
        if abs(back[name] - values[name]) > 1e-4:
            raise ControlError(f"{name} read back {back[name]} (wrote {values[name]})")
    return back


def write_declination(link, deg):
    """Set PATH's heading offset (deg) in g_path_config (RAM; lost on
    reset/reflash). Measured by the compass ritual's north pose -- absorbs
    declination and mounting yaw in one number."""
    deg = float(deg)
    if not (-90.0 <= deg <= 90.0):  # also rejects NaN
        raise ControlError(f"declination {deg} outside [-90, 90]")
    addr = symbol_address("g_path_config") + PATH_DECL_BYTE_OFFSET
    word = struct.unpack("<I", struct.pack("<f", deg))[0]
    link.write_word(addr, word)
    if link.read_words(addr, 1)[0] != word:
        raise ControlError("declination read back wrong")


def compute_six_pose_cal(poses):
    """Six-pose compass calibration. poses = [(x, y, z), ...] of averaged raw
    counts in the fixed order N, E, S, W, UP, DOWN. N is a known-true-north
    facing (pointed carefully); E/S/W only need to be ~90 deg apart; UP/DOWN
    are nose vertical, 180 deg apart about the pitch axis, any azimuth.

    The x/y offsets are the mean of the four planar poses (the horizontal
    field cancels over a full turn); the z offset is the UP/DOWN midpoint --
    the planar poses all see the same vertical field, so only a flip about a
    horizontal axis isolates off_z. Scales equalize the planar N-S and E-W
    spans. The heading offset (what to add to a mag heading to get a true
    bearing) is measured at the N pose -- it absorbs declination, mounting
    yaw and residual cal bias in one number, and is stored in path_mode's
    declination_deg.

    Returns (cal_values, heading_offset_deg, note)."""
    if len(poses) != 6:
        raise ControlError("need exactly 6 poses")
    n, e, s, w, up, dn = poses
    planar = (n, e, s, w)
    off_x = sum(p[0] for p in planar) / 4.0
    off_y = sum(p[1] for p in planar) / 4.0
    off_z = (up[2] + dn[2]) / 2.0
    span_x = abs(n[0] - s[0])
    span_y = abs(e[1] - w[1])
    span_z = abs(up[2] - dn[2])
    if min(span_x, span_y) < 100.0:
        raise ControlError(f"planar poses too similar (spans {span_x:.0f}/{span_y:.0f} counts)"
                           " -- rotate ~90 deg between facings")
    if span_z < 100.0:
        raise ControlError(f"vertical poses too similar (z span {span_z:.0f} counts)"
                           " -- flip a full 180 deg between nose-up and nose-down")
    mean_span = (span_x + span_y) / 2.0
    scale_x = mean_span / span_x
    scale_y = mean_span / span_y

    def wrap180(d):
        return (d + 180.0) % 360.0 - 180.0

    def heading(px, py, sx, sy):
        return _math.degrees(_math.atan2((py - off_y) * sy, (px - off_x) * sx)) % 360.0

    # Chirality check from the E pose: the poses were captured rotating
    # clockwise, so the corrected heading must *increase* by ~90 deg from N
    # to E. A mirrored (flipped) module runs backwards -- corrected with a
    # negative y scale, which turns the reflection back into a rotation
    # (the north-pose offset then rides on top as usual).
    h_n = heading(n[0], n[1], scale_x, scale_y)
    h_e = heading(e[0], e[1], scale_x, scale_y)
    mirrored = abs(wrap180((h_e - h_n) + 90.0)) < abs(wrap180((h_e - h_n) - 90.0))
    if mirrored:
        scale_y = -scale_y
        h_n = heading(n[0], n[1], scale_x, scale_y)
    # Corrected heading at the north pose -> offset to true north.
    heading_offset = wrap180(-h_n)
    values = {"off_x": off_x, "off_y": off_y, "off_z": off_z,
              "scale_x": scale_x, "scale_y": scale_y}
    ecc = abs(span_x - span_y) / mean_span
    note = (f"offset ({off_x:.0f}, {off_y:.0f}, {off_z:.0f}) counts, "
            f"scale ({scale_x:.3f}, {scale_y:.3f}), eccentricity {ecc:.1%}, "
            f"heading offset {heading_offset:+.1f} deg")
    if mirrored:
        note += " -- mirrored module detected, corrected with negative y scale"
    return values, heading_offset, note


def save_mag_cal_defaults(values):
    """Rewrite the kCalDefaults line in qmc5883.hpp so the next build boots
    with this calibration."""
    values = validate_mag_cal(values)
    with open(MAGCAL_HEADER, encoding="utf-8", newline="") as f:
        text = f.read()
    items = ", ".join(_cfloat(values[n]) for n in MAG_CAL_FIELDS)
    new, n = MAGCAL_RE.subn(lambda m: f"{m.group(1)}{items}{m.group(2)}", text)
    if n != 1:
        raise ControlError("could not find the MAGCAL-DEFAULTS-LINE in qmc5883.hpp")
    with open(MAGCAL_HEADER, "w", encoding="utf-8", newline="") as f:
        f.write(new)


def save_declination_default(deg):
    """Rewrite the declination value in main.cpp's g_path_config initializer
    (PATH-DEFAULTS-LINE) so the next build boots with this heading offset."""
    deg = float(deg)
    if not (-90.0 <= deg <= 90.0):
        raise ControlError(f"declination {deg} outside [-90, 90]")
    with open(MAIN_CPP, encoding="utf-8", newline="") as f:
        text = f.read()
    new, n = PATH_DECL_RE.subn(lambda m: f"{m.group(1)}{_cfloat(deg)}{m.group(2)}", text)
    if n != 1:
        raise ControlError("could not find the PATH-DEFAULTS-LINE in main.cpp")
    with open(MAIN_CPP, "w", encoding="utf-8", newline="") as f:
        f.write(new)


# ---- cruise card (speed hold + PATH altitude gains) ----
# CRUISE_RAM_FIELDS mirrors cruise_mode::Config. The card also exposes PATH's
# altitude gains, which live contiguously after the existing g_path_config
# fields. Defaults are saved to cruise_mode.hpp and main.cpp respectively.
CRUISE_RAM_FIELDS = ("kp_us_per_mps", "min_throttle_us", "max_throttle_us",
                     "target_mps")
PATH_ALTITUDE_FIELDS = ("k_h", "climb_max_mps", "descent_max_mps")
CRUISE_FIELDS = CRUISE_RAM_FIELDS + PATH_ALTITUDE_FIELDS
CRUISE_LIMITS = {
    "kp_us_per_mps": (0.0, 500.0),
    "min_throttle_us": (1000.0, 2000.0), "max_throttle_us": (1000.0, 2000.0),
    "target_mps": (0.0, 40.0),
    "k_h": (0.0, 2.0),
    "climb_max_mps": (0.0, 8.0), "descent_max_mps": (0.0, 8.0),
}
CRUISE_HEADER = FIRMWARE / "src" / "cruise_mode.hpp"
CRUISE_RE = re.compile(
    r"(constexpr Config kDefaults = \{)[^}]*(\};  // CRUISE-DEFAULTS-LINE)")
# count + three header floats + 16 waypoint pairs + abort/TIP floats.
PATH_ALTITUDE_BYTE_OFFSET = (4 + 2 * 16 + 2) * 4
PATH_ALTITUDE_RE = re.compile(
    r"(volatile path_mode::Config g_path_config = \{[^,]+, [^,]+, [^,]+, [^,]+, "
    r"\{\}, [^,]+, [^,]+, )[-+0-9.eEf]+, [-+0-9.eEf]+, [-+0-9.eEf]+"
    r"(, [-+0-9.eEf]+\};  // PATH-DEFAULTS-LINE)")


def validate_cruise(values):
    """Return a clean {field: float} dict or raise ControlError."""
    out = {}
    for name in CRUISE_FIELDS:
        if name not in values:
            raise ControlError(f"missing field {name}")
        try:
            v = float(values[name])
        except (TypeError, ValueError):
            raise ControlError(f"{name}: not a number")
        lo, hi = CRUISE_LIMITS[name]
        if not (v == v) or v < lo or v > hi:  # also rejects NaN
            raise ControlError(f"{name}: {v} outside [{lo}, {hi}]")
        out[name] = v
    if out["max_throttle_us"] < out["min_throttle_us"]:
        raise ControlError("max_throttle_us below min_throttle_us")
    return out


def read_cruise_config(link):
    """Read the Cruise config and PATH altitude gains as a float dict."""
    addr = symbol_address("g_cruise_config")
    vals = struct.unpack(f"<{len(CRUISE_RAM_FIELDS)}f",
                         struct.pack(f"<{len(CRUISE_RAM_FIELDS)}I",
                                     *link.read_words(addr, len(CRUISE_RAM_FIELDS))))
    out = {n: round(v, 6) for n, v in zip(CRUISE_RAM_FIELDS, vals)}
    addr = symbol_address("g_path_config") + PATH_ALTITUDE_BYTE_OFFSET
    vals = struct.unpack(f"<{len(PATH_ALTITUDE_FIELDS)}f",
                         struct.pack(f"<{len(PATH_ALTITUDE_FIELDS)}I",
                                     *link.read_words(addr, len(PATH_ALTITUDE_FIELDS))))
    out.update({n: round(v, 6) for n, v in zip(PATH_ALTITUDE_FIELDS, vals)})
    return out


def write_cruise_config(link, values):
    """Write the Cruise config and PATH altitude gains, then verify readback."""
    values = validate_cruise(values)
    addr = symbol_address("g_cruise_config")
    for i, name in enumerate(CRUISE_RAM_FIELDS):
        word = struct.unpack("<I", struct.pack("<f", values[name]))[0]
        link.write_word(addr + 4 * i, word)
    addr = symbol_address("g_path_config") + PATH_ALTITUDE_BYTE_OFFSET
    for i, name in enumerate(PATH_ALTITUDE_FIELDS):
        word = struct.unpack("<I", struct.pack("<f", values[name]))[0]
        link.write_word(addr + 4 * i, word)
    back = read_cruise_config(link)
    for name in CRUISE_FIELDS:
        if abs(back[name] - values[name]) > 1e-4:
            raise ControlError(f"{name} read back {back[name]} (wrote {values[name]})")
    return back


def save_cruise_defaults(values):
    """Save Cruise defaults and PATH altitude gains for the next build."""
    values = validate_cruise(values)
    with open(CRUISE_HEADER, encoding="utf-8", newline="") as f:  # keep line endings
        cruise_text = f.read()
    items = ", ".join(_cfloat(values[n]) for n in CRUISE_RAM_FIELDS)
    cruise_new, n = CRUISE_RE.subn(lambda m: f"{m.group(1)}{items}{m.group(2)}", cruise_text)
    if n != 1:
        raise ControlError("could not find the CRUISE-DEFAULTS-LINE in cruise_mode.hpp")
    with open(MAIN_CPP, encoding="utf-8", newline="") as f:
        main_text = f.read()
    items = ", ".join(_cfloat(values[n]) for n in PATH_ALTITUDE_FIELDS)
    main_new, n = PATH_ALTITUDE_RE.subn(
        lambda m: f"{m.group(1)}{items}{m.group(2)}", main_text)
    if n != 1:
        raise ControlError("could not find the PATH-DEFAULTS-LINE in main.cpp")
    with open(CRUISE_HEADER, "w", encoding="utf-8", newline="") as f:
        f.write(cruise_new)
    with open(MAIN_CPP, "w", encoding="utf-8", newline="") as f:
        f.write(main_new)
