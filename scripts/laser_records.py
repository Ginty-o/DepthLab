"""E196 offline decoder for the observed TX2 Wi-Fi line profile. No hardware I/O."""

import struct
from pathlib import Path

import numpy as np


def require(condition, message):
    if not condition:
        raise ValueError(message)


def records(buf, outer=True):
    """Check declared boundaries. JPEG content can contain apparent header bytes."""
    pos = 0
    while pos < len(buf):
        h = buf[pos : pos + 64]
        require(len(h) == 64 and h[:2] == b"=@" and h[56:] == b"\xfe\x01" * 4, "header")
        key = struct.unpack_from(">BBIII", h, 2)
        size = key[3]
        pos += 64
        payload = buf[pos : pos + size]
        require(len(payload) == size, "truncated record")
        if outer:
            require(payload.endswith(b"\xfe\x01" * 2), "missing Wi-Fi trailer")
            payload = payload[:-4]
        yield key, payload
        pos += size


def packed(data, offset, n, bits):
    """Four interleaved 32-value lanes per full 128 integers, then scalar tail."""
    require(0 <= bits <= 16 and 0 <= n <= 196608, "bit width or count")
    words = (n * bits + 31) // 32
    raw = np.frombuffer(data, "<u4", words, offset)
    mask = (1 << bits) - 1
    out = np.empty(n, dtype=np.int64)
    for start in range(0, n - 127, 128):
        i = (start // 32) * bits
        for lane in range(4):
            value = int.from_bytes(raw[i + lane : i + 4 * bits : 4].tobytes(), "little")
            out[start + lane : start + 128 : 4] = [
                (value >> (k * bits)) & mask for k in range(32)
            ]
    tail = n % 128
    if tail:
        value = int.from_bytes(raw[(n // 128) * 4 * bits :].tobytes(), "little")
        out[-tail:] = [(value >> (k * bits)) & mask for k in range(tail)]
    return out, offset + 4 * words


def prefix(data, n):
    """One page with 256-integer blocks and separately packed high bits."""
    words = np.frombuffer(data, "<u4")
    require(
        len(words) > 2 and int(words[0]) == (3 * n // 256) * 256 >= 2 * n, "page size"
    )
    header = 1 + int(words[1])
    require(2 <= header < len(words), "metadata offset")
    size = int(words[header])
    start = 4 * (header + 1)
    meta = data[start : start + size]
    pos = start + 4 * ((size + 3) // 4)
    require(pos + 4 <= len(data), "metadata size")
    mask = int(words[pos // 4])
    require(mask & ~0xFFFE == 0, "unsupported exception width")
    pos += 4
    high = {}
    for width in range(2, 17):
        if mask & (1 << (width - 1)):
            require(pos + 4 <= len(data), "missing exception count")
            count = int(words[pos // 4])
            require(0 < count <= 3 * n, "exception count")
            high[width], pos = packed(data, pos + 4, count, width)

    values = np.empty(int(words[0]), dtype=np.int64)
    low, index = 8, 0
    for start in range(0, len(values), 256):
        require(index + 2 <= size, "short block")
        width, count = meta[index : index + 2]
        index += 2
        block, low = packed(data, low, 256, width)
        if count:
            require(index + count + 1 <= size, "short exception list")
            extra = meta[index] - width
            indices = list(meta[index + 1 : index + 1 + count])
            require(
                len(set(indices)) == count and 1 <= extra <= 16 - width, "exceptions"
            )
            index += count + 1
            if extra == 1:
                block[indices] += 1 << width
            else:
                require(
                    extra in high and len(high[extra]) >= count, "missing high bits"
                )
                block[indices] += high[extra][:count] << width
                high[extra] = high[extra][count:]
        values[start : start + 256] = block
    require(
        low == 4 * header and index == size and not any(map(len, high.values())),
        "page end",
    )
    # The variable-length tail only belongs to the unknown third channel.
    return values[: 2 * n].reshape(2, n)


def coordinates(body):
    require(32 <= len(body) <= 2**21, "eye length")
    words, n, bits, tag = struct.unpack_from("<QIII", body)
    require((bits, tag) == (16, 0xFEBBEACC) and 256 <= n <= 21845, "eye header")
    offset = 21 + (3 * n) // 8
    require(offset + 4 * words + 12 == len(body), "word count")
    require(
        struct.unpack_from("<IQ", body, len(body) - 12) == (0xFEBBEAEE, len(body)),
        "footer",
    )
    sign = np.unpackbits(np.frombuffer(body[20:offset], np.uint8), bitorder="little")
    sign = sign[: 2 * n].reshape(2, n).astype(np.int64) * 2 - 1
    sign[:, 0] = 1
    x, y = np.cumsum(sign * prefix(body[offset:-12], n), axis=1)
    xy = np.column_stack((x * (2500.0 / 65535), y))
    require(((0 <= xy) & (xy < [1536, 1264])).all(), "outside sensor")
    return xy


def read_trial(path):
    """Return empty and populated events together. Never pair across event IDs."""
    path = Path(path)
    require(path.stat().st_size <= 128 * 1024**2, "file too large")
    events, mono = [], []
    for (kind, sensor, frame, _, ticks), body in records(path.read_bytes()):
        if (kind, sensor) == (1, 0):
            mono.append(body)
        if kind != 4:
            continue
        require(sensor in (0, 4), "unrecognized profile")
        if events:
            require(
                (frame, ticks) == (events[-1][0] + 1, events[-1][1] + 500), "event gap"
            )
        inner = list(records(body, outer=False))
        require(len(inner) == 4, "group length")
        eyes = []
        for (h, data), (k, s) in zip(inner, [(4, 0), (3, 0), (4, 16), (3, 16)]):
            require(
                h == (k, s + sensor, frame, len(data), ticks), "mixed sensor or time"
            )
            if k == 4 and sensor:
                eyes.append(coordinates(data))
            else:
                require(not data, "unexpected payload")
        events.append((frame, ticks, eyes))
    require(events, "no line events")
    return events, mono
