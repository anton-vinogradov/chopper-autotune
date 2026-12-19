"""A partial series must never look like a measurement of repeatability."""
import pytest

from chopper_autotune import dataset, tmc
from chopper_autotune.repeatability_report import summarize


def recording():
    registers = tmc.DRIVERS['2209'].default
    records = [dict(kind='baseline', id='baseline', status='ok', source='stream',
                    score=dict(samples=2000, median_magnitude=10, p95_magnitude=20))]
    for i in range(8):
        for direction in (1, -1):
            records.append(dict(kind='move', source='stream', **registers.fields(),
                                id=dataset.measurement_id(registers, 98, i, direction),
                                speed=98, direction=direction, iteration=i, elapsed_s=2 * len(records),
                                status='ok', score=dict(samples=1500, median_magnitude=2000,
                                                        p95_magnitude=2500, clicks=0)))
    return dict(mode='repeatability', version='0.3.0', driver='2209', motor='B', kinematics='corexy',
                registers=registers.fields(), speed=98, iterations=8, moves=16, accel=1000,
                travel=99.764, measure_time=.92, trim=.1, capture='stream', sensor='adxl345',
                motor_settings=dict(run_current=.8, microsteps=16, interpolate=True),
                live_run_current=.79, setup={}, cleanup_complete=True, records=records)


def test_ranges_keep_the_forward_and_reverse_strokes_separate():
    run = recording()
    run['records'][1]['score']['median_magnitude'] = 2100
    run['records'][2]['score']['clicks'] = 1
    summary = summarize(run)
    a, b = [summary['directions'][side] for side in ('forward', 'reverse')]
    assert summary['complete'] and a['count'] == b['count'] == 8
    assert a['range_pct'] == 5 and b['range_pct'] == 0
    assert a['clicks'] == 0 and b['clicks'] == 1


def test_a_weak_return_warns_only_on_that_side():
    run = recording()
    run['records'][2]['score']['median_magnitude'] = 20
    lines = summarize(run)['lines']
    warning, = [line for line in lines if 'Near noise floor' in line]
    assert warning.startswith('reverse')


@pytest.mark.parametrize('defect', ['baseline', 'missing', 'failed', 'overflow', 'duplicate',
                                    'direction', 'setting', 'speed', 'cleanup'])
def test_withhold_ranges_when_the_plan_did_not_finish(defect):
    run = recording()
    records = run['records']
    if defect == 'baseline':
        records[0]['score']['overflows'] = 1
    elif defect == 'missing':
        records.pop()
    elif defect == 'failed':
        records[-1]['status'] = 'failed'
    elif defect == 'overflow':
        records[-1]['score']['overflows'] = 1
    elif defect == 'duplicate':
        records[8] = records[6]
    elif defect == 'direction':
        records[1], records[2] = records[2], records[1]
    elif defect == 'setting':
        records[2]['toff'] = 4
    elif defect == 'speed':
        records[2]['speed'] = 99
    else:
        run['cleanup_complete'] = False
    result = summarize(run)
    assert not result['complete'] and 'directions' not in result
