"""Recompute every result with Python's standard library."""

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import csv
from hashlib import sha256
import json
from math import cos, isclose, sin
from pathlib import Path
from statistics import median


def distance(stop, data, shift):
    frames = stop['frames']
    if stop['replayMissing']:
        return None, 'missing_matched_replay'
    if len(frames)<data['minimumPositionSamples']:
        return None, 'insufficient_positions'
    clock = [item['relativeMs'] for item in frames]
    first = bisect_right(clock, shift)-1
    end = shift+data['horizonMs']
    last = bisect_left(clock, end)
    if first<0 or last>=len(clock):
        return None, 'missing_endpoint_bracket'
    segment = frames[first:last+1]
    if (len(segment)<data['minimumPositionSamples']
            or max(b-a for a,b in zip(clock[first:last],clock[first+1:last+1]))>data['maxBracketGapMs']):
        return None, 'camera_gap'
    if len({(p['segment'],p['provenance']) for p in segment})!=1:
        return None, 'mixed_camera_segment_or_pose_provenance'

    def xy_at(time):
        i = bisect_left(clock,time)
        if clock[i]==time:
            return tuple(frames[i]['xyMm'])
        fraction = (time-clock[i-1])/(clock[i]-clock[i-1])
        return tuple(a+fraction*(b-a) for a,b in zip(frames[i-1]['xyMm'],frames[i]['xyMm'],strict=True))

    x,y = xy_at(shift)
    u,v = xy_at(end)
    heading = stop['laneHeadingRad']
    return (u-x)*cos(heading)+(v-y)*sin(heading), 'qualified'


def verify(study, brake, result):
    data = json.loads((study/'data/optical-brake-holdout.json').read_bytes())
    matlab = json.loads(result.read_bytes())
    fixture_raw = (brake/'data/brake-fixture.json').read_bytes()
    assert sha256(fixture_raw).hexdigest()==data['fixtureSha256']
    predictions = brake/'results/brake-predictions.csv'
    assert sha256(predictions.read_bytes()).hexdigest()==data['predictionSha256']
    source = json.loads(fixture_raw)['observations']
    holdout = {row['id']: row for row in source if row['split']=='evaluation'}
    stop_rows = {row['id']: row for row in data['observations']}
    predicted = defaultdict(list)
    with predictions.open(encoding='utf-8',newline='') as stream:
        for row in csv.DictReader(stream):
            predicted[int(row['caseId'])].append(row)
    cases = {row['id']: row for row in matlab['cases']}
    assert set(cases)==set(holdout)==set(stop_rows)

    def equals(a,b):
        return a is None and b is None or a is not None and b is not None and isclose(a,b,rel_tol=0,abs_tol=1e-9)

    checked = defaultdict(list)
    for identity,stop in stop_rows.items():
        assert all(stop[key]==value for key,value in holdout[identity].items())
        values = predicted[identity]
        case = cases[identity]
        for reduced,key,clamp in (('rollingTravelMm','rollingModelMps',False),
                                  ('fittedTravelMm','fullBrakeModelMps',False),('otosTravelMm','measured',True)):
            signal = [float(row[key]) for row in values]
            if clamp:
                signal = [max(x,0) for x in signal]
            native_ms = 1000*sum((float(b['repeatedTimeS'])-float(a['repeatedTimeS']))*(u+v)/2
                                 for a,b,u,v in zip(values[:-1],values[1:],signal[:-1],signal[1:],strict=True))
            assert equals(native_ms,case[reduced]), (identity,reduced)
        for index,shift in enumerate(data['referenceQueryOffsetsMs']):
            dist,reason = distance(stop,data,shift)
            checked[shift].append((identity,dist))
            assert reason == case['qualificationByOffset'][index], (identity,shift,reason)
            assert equals(dist,case['opticalTravelByOffsetMm'][index]), (identity,shift)
    excluded = set(matlab['caseIdsOutsideFitSpeed'])
    complete = set(holdout)-excluded
    for values in checked.values():
        complete.intersection_update(i for i,x in values if x is not None)
    assert complete==set(matlab['commonInRangeIds'])
    for report in matlab['summary']:
        shift = report['referenceOffsetMs']
        eligible = [(cases[i],x) for i,x in checked[shift] if x is not None and i not in excluded]
        for subset,key in ((eligible,'qualifiedInRange'),
                           ([(row,x) for row,x in eligible if row['id'] in complete],'commonInRange')):
            assert report[key]['stops']==len(subset)
            for model in ('rolling','fitted'):
                errors = [abs(row[model+'TravelMm']-ref) for row,ref in subset]
                assert equals(median(errors) if errors else None,report[key][model+'MedianAbsoluteErrorMm'])
    print(f'Independently checked {len(cases)} stops across {len(checked)} clock offsets.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('study','brake','result'):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    verify(args.study,args.brake,args.result)
