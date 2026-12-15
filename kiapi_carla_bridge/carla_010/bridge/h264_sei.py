"""
Simulation stamp of a camera frame carried inside its H.264 access unit (Annex B byte stream).

The stamp is one SEI NAL unit, user_data_unregistered (payload type 5): a fixed UUID followed by
int32 sec, uint32 nanosec and uint64 frame (big endian). RTSP keeps the NAL units, so the receiver
gets the CARLA stamp of the frame instead of its arrival time. No carla import: the remote receive
node uses this module without a CARLA client.
"""

import struct

STAMP_UUID = b'kiapi-carla-stmp'
_PAYLOAD = struct.Struct('>iIQ')
_START_CODE = b'\x00\x00\x00\x01'
_SEI_TYPE = 6
_USER_DATA_UNREGISTERED = 5


def _escape(rbsp):
    """Insert emulation prevention bytes (00 00 0x with x <= 3 becomes 00 00 03 0x)."""
    out = bytearray()
    zeros = 0
    for b in rbsp:
        if zeros >= 2 and b <= 3:
            out.append(3)
            zeros = 0
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def _unescape(ebsp):
    out = bytearray()
    zeros = 0
    for b in ebsp:
        if zeros >= 2 and b == 3:
            zeros = 0
            continue
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def build_sei(sec, nanosec, frame):
    """SEI NAL unit with start code for one frame stamp."""
    payload = STAMP_UUID + _PAYLOAD.pack(int(sec), int(nanosec), int(frame) & 0xFFFFFFFFFFFFFFFF)
    rbsp = bytes([_USER_DATA_UNREGISTERED, len(payload)]) + payload + b'\x80'
    return _START_CODE + bytes([_SEI_TYPE]) + _escape(rbsp)


def split_nals(au):
    """(start, end) of each NAL unit (header byte included, start code excluded) in an Annex B buffer."""
    starts = []
    n = len(au)
    i = au.find(b'\x00\x00\x01')
    while i >= 0:
        starts.append(i + 3)
        i = au.find(b'\x00\x00\x01', i + 3)
    nals = []
    for k, start in enumerate(starts):
        end = starts[k + 1] - 3 if k + 1 < len(starts) else n
        # A 4-byte start code leaves one zero before the next 00 00 01.
        while end > start and au[end - 1] == 0 and k + 1 < len(starts):
            end -= 1
        nals.append((start, end))
    return nals


def insert(au, sec, nanosec, frame):
    """Return the access unit with the stamp SEI before its first slice NAL unit."""
    au = bytes(au)
    sei = build_sei(sec, nanosec, frame)
    for start, _ in split_nals(au):
        if 1 <= (au[start] & 0x1F) <= 5:
            # Back up over the start code (3 or 4 bytes).
            pos = start - 3
            if pos > 0 and au[pos - 1] == 0:
                pos -= 1
            return au[:pos] + sei + au[pos:]
    return au + sei


def has_idr(au):
    """True if the access unit holds an IDR slice (a decoder can start there)."""
    au = bytes(au)
    return any(end > start and (au[start] & 0x1F) == 5 for start, end in split_nals(au))


def _sei_messages(rbsp):
    i, n = 0, len(rbsp)
    while i < n and rbsp[i] != 0x80:
        ptype = 0
        while i < n and rbsp[i] == 0xFF:
            ptype += 255
            i += 1
        if i >= n:
            return
        ptype += rbsp[i]
        i += 1
        size = 0
        while i < n and rbsp[i] == 0xFF:
            size += 255
            i += 1
        if i >= n:
            return
        size += rbsp[i]
        i += 1
        yield ptype, rbsp[i:i + size]
        i += size


def parse(au):
    """(sec, nanosec, frame) from the stamp SEI of an access unit, or None."""
    au = bytes(au)
    for start, end in split_nals(au):
        if end <= start or (au[start] & 0x1F) != _SEI_TYPE:
            continue
        for ptype, payload in _sei_messages(_unescape(au[start + 1:end])):
            if ptype == _USER_DATA_UNREGISTERED and len(payload) >= 16 + _PAYLOAD.size \
                    and payload[:16] == STAMP_UUID:
                return _PAYLOAD.unpack(payload[16:16 + _PAYLOAD.size])
    return None
