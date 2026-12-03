"""services.amr.lane_trace 순수 시험 — python3 -m pytest services/amr/tests -q"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from lane_trace import analyze, cross_track, split_moves  # noqa: E402


def row(t, tx, ty, ax=None, ay=None, leg='to_B'):
    return {'t': t, 'tx': tx, 'ty': ty, 'tyaw': 0., 'ax': tx if ax is None else ax,
            'ay': ty if ay is None else ay, 'ayaw': 0., 'leg': leg, 'carrying': True}


def test_cross_track_sign_left_positive():
    assert abs(cross_track((1., .1), (0., 0.), (2., 0.)) - .1) < 1e-12
    assert abs(cross_track((1., -.1), (0., 0.), (2., 0.)) + .1) < 1e-12


def test_split_moves_ignores_stops_and_short_moves():
    rows = [row(0., 0., 0.), row(.05, 0., 0.)]                              # 멈춤
    rows += [row(.05 + .05 * k, .05 * k, 0.) for k in range(1, 21)]        # 1 m 이동 (1 m/s)
    rows += [row(1.1 + .05 * k, 1., 0.) for k in range(1, 21)]             # 1 s 멈춤
    rows += [row(2.1 + .05 * k, 1. + .01 * k, 0.) for k in range(1, 6)]    # 5 cm 정밀 이동 → 뺌
    segs = split_moves(rows)
    assert len(segs) == 1
    s, e = segs[0]
    assert rows[s]['tx'] == 0. and abs(rows[e]['tx'] - 1.) < 1e-9


def test_analyze_separates_true_offset_from_amcl_error():
    # 실제로는 레인 위(y 0)인데 AMCL은 가운데에서 0.2 m 옆이라고 봄 → 실제 이탈 0, AMCL 이탈·오차 0.2
    rows = [row(0., 0., 0.)]
    for k in range(1, 21):
        ay = .2 if k == 10 else 0.
        rows.append(row(.05 * k, .1 * k, 0., ay=ay))
    res = analyze(rows)
    assert len(res) == 1
    r = res[0]
    assert abs(r['true_cross_max']) < 1e-9
    assert abs(r['amcl_cross_max'] - .2) < 1e-9
    assert abs(r['amcl_err_max'] - .2) < 1e-9
    assert r['carrying'] and r['leg'] == 'to_B'
