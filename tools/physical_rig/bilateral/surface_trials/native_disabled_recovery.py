"""Disabled raw-feedback gate for a latched broker restart.

Absolute position is anchored to an earlier genuine driver snapshot.  The
native encoder delta carries one bin of uncertainty; this is not a fresh
driver snapshot or a substitute for the startup absolute-position readback.
"""
import math

BIN = 25.0 / 65535
PORTS = {1: "8081", 2: "8082", 3: "8088"}
B_FACES = (-334.6834718193886, -328.99126610741183)


def decode_disabled(row):
    d = bytes.fromhex(row["data"])
    if (row["kind"] != "RX" or row["id"] != 0 or len(d) != 8
            or row["length"] != 8 or row["channel"] != 0
            or any(row[k] for k in ("fd", "brs", "extended", "rtr", "error"))):
        raise ValueError("Invalid native feedback envelope")
    if d[0] not in PORTS or (d[1] == 0 and d[2] in (0x33, 0x55, 0xAA)):
        raise ValueError("Not disabled native feedback")
    return dict(axis=d[0], ns=row["ns"],
                position=((d[1] << 8) | d[2]) * 25.0 / 65535 - 12.5,
                velocity=((d[3] << 4) | (d[4] >> 4)) * 100.0 / 4095 - 50,
                torque=(((d[4] & 15) << 8) | d[5]) * 20.0 / 4095 - 10,
                mos_temperature=d[6], rotor_temperature=d[7])


def pose_from_native(snapshot, row, now_ns, after_ns):
    n = decode_disabled(row)
    axis = n["axis"]
    if not (after_ns < n["ns"] <= now_ns and now_ns - n["ns"] < 20_000_000):
        raise ValueError("Disabled native feedback must follow STOP and be fresh")
    anchor = snapshot[PORTS[axis]]["state"]
    if not anchor["absolute_position_valid"]:
        raise ValueError("No absolute calibration anchor")
    delta = (n["position"] - anchor["native_position"] + 12.5) % 25 - 12.5
    absolute = anchor["position"] + delta
    values = (delta, absolute, n["velocity"], n["torque"])
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Nonfinite native/calibration value")
    displacement_limit, velocity_limit = (.2, .5) if axis == 2 else (.015, .1)
    if abs(delta) > displacement_limit or abs(n["velocity"]) > velocity_limit or abs(n["torque"]) > .8:
        raise ValueError("Disabled physical guard exceeded")
    if max(n["mos_temperature"], n["rotor_temperature"]) >= (48 if axis == 3 else 50):
        raise ValueError("Temperature guard exceeded")
    if axis == 2 and min(absolute - BIN - B_FACES[0], B_FACES[1] - absolute - BIN) < .15:
        raise ValueError("B absolute face reserve insufficient")
    return dict(native=n, absolute_estimate=absolute, uncertainty_rad=BIN,
                native_delta=delta, anchor_absolute=anchor["position"],
                anchor_native=anchor["native_position"],
                method="genuine prior absolute snapshot plus wrapped native delta")


def terminal_reference(snapshot, latest, now_ns, stop_ns):
    if set(latest) != {1, 2, 3}:
        raise ValueError("All three axes need independent raw disabled evidence")
    return {str(i): pose_from_native(snapshot, latest[i], now_ns, stop_ns)
            for i in (1, 2, 3)}
