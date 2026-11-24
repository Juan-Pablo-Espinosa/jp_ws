#!/usr/bin/env python3
"""SOLUTION of exercise 1: decode RobStride feedback frames by hand (lesson 2).

A feedback frame (type 2) from an RS04 arrived on can0:
    ID   = 0x028009FD                 (29-bit extended)
    DATA = 8E E7 78 BF 92 58 01 3A

RS04 ranges (ModelSpec in src/nova_motor_core/src/protocol.cpp):
    position +-12.57 rad, velocity +-15 rad/s, torque +-120 N*m; temperature = raw * 0.1 degC
ID layout: type << 24 | mode << 22 | fault bits << 16 | motor id << 8 | host id (0xFD)
fault bits: 0 undervoltage, 1 overcurrent, 2 overtemperature, 3 magnetic encoder,
            4 stall/overload, 5 uncalibrated

Fill in the three TODO functions, then run:  python3 ex01_decode_feedback.py
"""


def decode_u16(raw, lo, hi):
    """16-bit value -> number in [lo, hi] (linear)."""
    return lo + raw / 65535.0 * (hi - lo)


def decode_id(can_id):
    """-> dict(type=..., mode=..., faults=..., motor=..., host=...)"""
    return dict(type=(can_id >> 24) & 0x1F, mode=(can_id >> 22) & 0x3, faults=(can_id >> 16) & 0x3F,
                motor=(can_id >> 8) & 0xFF, host=can_id & 0xFF)


def decode_feedback(can_id, data):
    """-> dict(motor, mode, faults, position, velocity, torque, temperature) for an RS04."""
    i = decode_id(can_id)
    be = lambda k: (data[k] << 8) | data[k + 1]
    return dict(motor=i['motor'], mode=i['mode'], faults=i['faults'],
                position=decode_u16(be(0), -12.57, 12.57), velocity=decode_u16(be(2), -15.0, 15.0),
                torque=decode_u16(be(4), -120.0, 120.0), temperature=be(6) * 0.1)


# ------------------------------------------------------------------ checks (do not edit)
def _check():
    ok = True

    def expect(what, got, want, tol=1e-3):
        nonlocal ok
        good = (abs(got - want) <= tol) if isinstance(want, float) else got == want
        print('%-38s %-12s %s' % (what, got if not isinstance(got, float) else '%.4f' % got,
                                  'ok' if good else 'WRONG (expected %s)' % want))
        ok &= good

    try:
        expect('decode_u16(0, -1, 1)', decode_u16(0, -1.0, 1.0), -1.0)
        expect('decode_u16(65535, -1, 1)', decode_u16(65535, -1.0, 1.0), 1.0)
        expect('decode_u16(32768, -15, 15)  (~0)', decode_u16(32768, -15.0, 15.0), 0.0002, 1e-3)
        i = decode_id(0x028009FD)
        expect('type', i['type'], 2)
        expect('mode (2 = run)', i['mode'], 2)
        expect('faults', i['faults'], 0)
        expect('motor id', i['motor'], 9)
        expect('host', i['host'], 0xFD)
        f = decode_feedback(0x028009FD, [0x8E, 0xE7, 0x78, 0xBF, 0x92, 0x58, 0x01, 0x3A])
        expect('position rad', f['position'], 1.4637)
        expect('velocity rad/s', f['velocity'], -0.85)
        expect('torque N*m', f['torque'], 17.2, 2e-3)
        expect('temperature degC', f['temperature'], 31.4)
        g = decode_id(0x02040DFD)
        expect('2nd frame: motor', g['motor'], 13)
        expect('2nd frame: mode (0 = reset)', g['mode'], 0)
        expect('2nd frame: faults (bit 2 = overtemp)', g['faults'], 0x04)
    except NotImplementedError:
        print('-> fill in the TODO functions first')
        return
    print('\nALL CHECKS PASSED' if ok else '\nnot yet - look at the WRONG lines')
    if ok:
        print('Bonus: which motor is the 2nd frame, what is wrong with it, and what does the node do?')


if __name__ == '__main__':
    _check()
