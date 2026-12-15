from kiapi_carla_bridge.carla_010.bridge import h264_sei

SPS = b'\x00\x00\x00\x01\x67\x42\xc0\x1f\x8c\x8d\x40'
PPS = b'\x00\x00\x00\x01\x68\xce\x3c\x80'
IDR = b'\x00\x00\x01\x65\x88\x84\x00\x33\xff'
P_SLICE = b'\x00\x00\x00\x01\x41\x9a\x02\x03'


def test_round_trip_before_first_slice():
    au = SPS + PPS + IDR
    out = h264_sei.insert(au, 12, 345000000, 6789)
    assert h264_sei.parse(out) == (12, 345000000, 6789)
    types = [out[s] & 0x1F for s, _ in h264_sei.split_nals(out)]
    assert types == [7, 8, 6, 5]
    assert out.endswith(IDR)


def test_emulation_prevention():
    # Zero runs in the payload must be escaped and restored.
    out = h264_sei.insert(P_SLICE, 0, 0, 0)
    sei_start, sei_end = h264_sei.split_nals(out)[0]
    assert b'\x00\x00\x00' not in out[sei_start:sei_end]
    assert h264_sei.parse(out) == (0, 0, 0)
    out = h264_sei.insert(P_SLICE, 1, 3, 2 ** 40 + 1)
    assert h264_sei.parse(out) == (1, 3, 2 ** 40 + 1)


def test_negative_sec_and_large_frame():
    out = h264_sei.insert(P_SLICE, -2, 999999999, 2 ** 64 - 1)
    assert h264_sei.parse(out) == (-2, 999999999, 2 ** 64 - 1)


def test_no_stamp():
    assert h264_sei.parse(SPS + PPS + IDR) is None
    foreign = b'\x00\x00\x00\x01\x06\x05\x14' + b'x' * 16 + b'\x00\x01\x02\x03\x80'
    assert h264_sei.parse(foreign + P_SLICE) is None


def test_has_idr():
    assert h264_sei.has_idr(SPS + PPS + IDR)
    assert not h264_sei.has_idr(P_SLICE)
    assert h264_sei.has_idr(h264_sei.insert(SPS + PPS + IDR, 1, 2, 3))
