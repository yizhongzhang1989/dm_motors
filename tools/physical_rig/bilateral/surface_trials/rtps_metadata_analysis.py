"""Decode the observer's bounded HEARTBEAT/GAP records without ROS or writes."""
import csv
from pathlib import Path


def decode(row):
    result = {key: int(row[key]) for key in
              ("kind", "tid", "host_ns", "flags", "length", "size")}
    prefix = bytes.fromhex(row["prefix"])
    body = bytes.fromhex(row["body"])
    assert len(prefix) == 12 and len(body) == result["size"]
    assert result["kind"] in (7, 8)
    assert result["length"] >= result["size"] >= 28
    endian = "little" if result["flags"] & 1 else "big"

    def word(offset):
        return int.from_bytes(body[offset:offset + 4], endian)

    def sequence(offset):
        high = int.from_bytes(body[offset:offset + 4], endian, signed=True)
        assert high >= 0
        return (high << 32) | word(offset + 4)

    result.update(prefix=prefix.hex(), reader=body[:4].hex(),
                  writer=body[4:8].hex(), first=sequence(8),
                  last_or_base=sequence(16))
    assert result["first"] > 0
    if result["kind"] == 7:
        assert result["last_or_base"] >= result["first"] - 1
        result.update(heartbeat_count=word(24),
                      history_span=result["last_or_base"] - result["first"] + 1)
    else:
        bits = word(24)
        assert bits <= 256 and result["last_or_base"] >= result["first"]
        assert len(body) >= 28 + 4 * ((bits + 31) // 32)
        # RTPS bitmap bit zero is the most significant bit of the first word.
        missing = [result["last_or_base"] + i for i in range(bits)
                   if word(28 + 4 * (i // 32)) & (1 << (31 - i % 32))]
        result.update(num_bits=bits, bitmap_missing=missing,
                      contiguous_gap=result["last_or_base"] - result["first"])
    return result


def read(path: Path):
    lines = path.read_text().splitlines()
    assert lines and lines[-1].startswith("# count=")
    footer = dict(x.split("=") for x in lines[-1][2:].split())
    assert footer["overflow"] == "0"
    rows = [decode(row) for row in csv.DictReader(lines[:-1])]
    assert len(rows) == int(footer["count"])
    return rows
