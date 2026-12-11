"""DYP-A01 UART protocol parser."""
from safe_landing.dyp_a01 import FrameParser, checksum, fcu_range, make_frame, parse_frame


def test_datasheet_example_frame():
    # 0xFF 0x07 0xA1 0xA7 = 0x07A1 = 1953 mm
    r = parse_frame(bytes((0xFF, 0x07, 0xA1, 0xA7)))
    assert r is not None and abs(r.distance_m - 1.953) < 1e-9 and r.valid


def test_bad_checksum_is_dropped():
    assert parse_frame(bytes((0xFF, 0x07, 0xA1, 0xA8))) is None
    assert checksum(0x07, 0xA1) == 0xA7


def test_stream_with_garbage_and_split_frames():
    p = FrameParser()
    stream = b"\x12\x34" + make_frame(1500) + b"\xff\x00" + make_frame(2500)
    out = p.feed(stream[:5]) + p.feed(stream[5:9]) + p.feed(stream[9:])
    assert [round(r.distance_m, 3) for r in out] == [1.5, 2.5]


def test_0xff_inside_data_resyncs():
    # 0xFF in the data and checksum bytes looks like a header; the checksum
    # tells the real frame boundary.
    frames = make_frame(0x1DFE) + make_frame(0x00FF) + make_frame(0xFF01)
    out = FrameParser().feed(b"\xff" + frames)
    assert [r.distance_m for r in out] == [0x1DFE / 1000, 0x00FF / 1000, 0xFF01 / 1000]


def test_out_of_range_readings_are_not_valid():
    for mm, valid in ((0, False), (200, False), (280, True), (7500, True), (7600, False)):
        r = parse_frame(make_frame(mm))
        assert r.valid is valid, mm


def test_only_usable_readings_go_to_the_flight_controller():
    assert fcu_range(parse_frame(make_frame(1953))) == 1.953
    assert fcu_range(parse_frame(make_frame(0))) is None
