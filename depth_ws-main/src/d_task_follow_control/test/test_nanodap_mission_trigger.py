from d_task_follow_control.nanodap_mission_trigger import FrameParser


def parse(chunks):
    values = []
    parser = FrameParser(values.append)
    for chunk in chunks:
        parser.feed(chunk)
    return values


def test_expected_trigger_frame():
    assert parse([bytes.fromhex('AA 01 01 01')]) == [0x01]


def test_fragmented_frame():
    assert parse([b'\xAA', b'\x01\x01', b'\x7F']) == [0x7F]


def test_noise_and_multiple_frames():
    stream = bytes.fromhex('00 FF AA 01 01 12 AA 01 01 FE')
    assert parse([stream]) == [0x12, 0xFE]


def test_partial_prefix_survives_between_reads():
    assert parse([b'noise\xAA\x01', b'\x01\x33']) == [0x33]
