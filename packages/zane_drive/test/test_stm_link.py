from zane_drive.stm_link import checksum, cmd, gains, parse, twist_to_cmd, zero_yaw, US_PER_MPS


def test_cmd_frame_and_checksum():
    f = cmd(7, 'H', 178, 1571.2)
    assert f == f'$C,7,H,178,1571*{checksum("C,7,H,178,1571"):02X}\n'.encode()
    assert zero_yaw() == f'$Z*{checksum("Z"):02X}\n'.encode()
    assert gains(2, 75, 45, 25, 120, 1.2).startswith(b'$K,2,75,45,25,120,1.2*')


def _line(body):
    return f'#{body}*{checksum(body):02X}\n'


def test_parse_imu_and_status():
    kind, d = parse(_line('I,1234,10,-20,300,100,-50,9810,-1571'))
    assert kind == 'I' and d['ms'] == 1234 and d['gz'] == 0.3 and d['az'] == 9.81 and d['yaw'] == -1.571
    kind, d = parse(_line('S,99,7,H,1322,1340,10').encode())
    assert kind == 'S' and d['mode'] == 'H' and d['right_us'] == 1322 and d['calibrated'] and d['saturated']
    assert not d['failsafe']


def test_parse_rejects_bad_lines():
    good = _line('I,1,1,1,1,1,1,1,1')
    assert parse(good.replace('I,1,1', 'I,1,2')) is None       # checksum no longer matches
    assert parse('garbage') is None
    assert parse(_line('I,1,2')) is None                        # wrong field count
    assert parse(_line('I,a,1,1,1,1,1,1,1')) is None            # not a number


def test_twist_mapping():
    assert twist_to_cmd(0.0, 0.0, 0.3, 236, 300, 60) == ('S', 0, 0)
    assert twist_to_cmd(0.0, 0.6, 0.3, 236, 300, 60) == ('P', 236, 1000)
    assert twist_to_cmd(0.0, -0.6, 0.3, 236, 300, 60) == ('P', 236, -1000)
    assert twist_to_cmd(-0.2, 0.0, 0.3, 236, 300, 60) == ('S', 0, 0)       # never backward
    m, e, a = twist_to_cmd(0.15, 0.0, 0.3, 236, 300, 60)
    assert (m, e) == ('H', 178) and abs(a - 300) < 1e-6
    m, e, a = twist_to_cmd(0.105, 0.3, 0.0, 236, 300, 60)                 # steer zone: 70 % speed, curving left
    assert m == 'R' and e == round(0.105 * US_PER_MPS) and abs(a - 300) < 1e-6
    assert twist_to_cmd(5.0, 0.0, 0.0, 236, 300, 60)[1] == 300             # clamped to max
    assert twist_to_cmd(0.001, 0.0, 0.0, 236, 300, 60)[1] == 60            # at least the minimum that moves
