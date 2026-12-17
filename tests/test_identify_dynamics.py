import csv
import math

import numpy as np
import pytest

from scripts.diagnostics.identify_dynamics import identify, inspect_legacy


def write(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def trial(tmp_path, *, axis=0, amplitude=8, delay=.2, tau=.3, zero=False, invalid=False, mixed=False):
    t = np.arange(0, 3.51, 1/120)
    start, stop = 1., 1.8
    def step(v):
        v = np.maximum(v, 0)
        return v-tau*(1-np.exp(-v/tau))
    h = amplitude*(step(t-start-delay)-step(t-stop-delay))
    rng = np.random.default_rng(42)
    g = np.array([-.002, .0003, .005]) if not zero else np.zeros(3)
    local = h[:, None]*g + t[:, None]*[.001, -.0005, .002] + rng.normal(0, .00015, (len(t), 3))
    heading = .7
    yaw = heading + (np.deg2rad(h*(-.6)) if axis == 3 else np.zeros(len(t)))
    if axis == 3:
        yaw += rng.normal(0, np.deg2rad(.02), len(t))
    c,s = math.cos(heading),math.sin(heading)
    xyz = np.column_stack((c*local[:,0]+s*local[:,2],local[:,1],-s*local[:,0]+c*local[:,2]))
    poses = [dict(rigid_body_id=15,session_generation=0,frame_number=i,tracking_valid=int(not(invalid and i==150)),
                  reported_tracking_valid=1,received_monotonic_seconds=time,source_timestamp_seconds=time-100,
                  x_m=p[0],y_m=p[1],z_m=p[2],qx=0,qy=math.sin(y/2),qz=0,qw=math.cos(y/2)) for i,(time,p,y) in enumerate(zip(t,xyz,yaw))]
    commands=[]
    for i in range(71):
        time=i/20
        rc=[0]*4
        if start<=time<stop:
            rc[axis]=amplitude
            if mixed: rc[(axis+1)%4]=1
        commands.append(dict(dispatch_monotonic_seconds=time,rc_dispatch='completed', **dict(zip(('rc_lr','rc_fb','rc_ud','rc_yaw'),rc))))
    p,c=tmp_path/'poses.csv',tmp_path/'commands.csv'
    write(p,poses); write(c,commands)
    return p,c


@pytest.mark.parametrize('amplitude',[8,-8])
def test_translation(tmp_path,amplitude):
    p,c=trial(tmp_path,amplitude=amplitude)
    r=identify(p,c,source_clock=True)
    assert r['channel']=='lr'
    assert r['gain']==pytest.approx([-.002,.0003,.005],abs=.00015)
    assert r['delay_s']==pytest.approx(.2,abs=.0251)
    assert r['tau_s']==pytest.approx(.3,abs=.0501)
    assert r['status']=='candidate_only',r


def test_yaw(tmp_path):
    p,c=trial(tmp_path,axis=3)
    r=identify(p,c)
    assert r['gain']==pytest.approx([-.6],abs=.03)
    assert r['delay_s']==pytest.approx(.2,abs=.0251)
    assert r['tau_s']==pytest.approx(.3,abs=.0501)


@pytest.mark.parametrize('kwargs,match',[({'invalid':True},'Invalid tracking'),({'mixed':True},'isolated')])
def test_reject(tmp_path,kwargs,match):
    p,c=trial(tmp_path,**kwargs)
    with pytest.raises(ValueError,match=match): identify(p,c)


def test_no_response(tmp_path):
    p,c=trial(tmp_path,zero=True)
    r=identify(p,c)
    assert r['status']=='review_required'
    assert 'response too small relative to baseline noise' in r['warnings']


def test_legacy(tmp_path):
    p=tmp_path/'legacy.csv'
    p.write_text('phase,rc_dispatch\noutbound,completed\noutbound,\n')
    r=inspect_legacy(p)
    assert r['completed_calls']==1 and not r['identifiable']


def test_quantized_receive_clock(tmp_path):
    p,c=trial(tmp_path)
    with p.open() as stream:
        rows=list(csv.DictReader(stream))
    for r in rows:
        r['received_monotonic_seconds']=round(float(r['received_monotonic_seconds'])*64)/64
    write(p,rows)
    with pytest.raises(ValueError,match='strictly increasing'):
        identify(p,c)
    r=identify(p,c,source_clock=True)
    assert r['delay_s']==pytest.approx(.2,abs=.0251)


def test_missing_command_record(tmp_path):
    p,c=trial(tmp_path)
    with c.open() as stream:
        rows=list(csv.DictReader(stream))
    write(c,rows[:10]+rows[15:])
    with pytest.raises(ValueError,match='discontinuous'):
        identify(p,c)


def test_insufficient_pre_interval(tmp_path):
    p,c=trial(tmp_path)
    with p.open() as stream:
        rows=list(csv.DictReader(stream))
    write(p,rows[90:])
    with pytest.raises(ValueError,match='neutral observations'):
        identify(p,c)


def test_one_missing_command_and_overlapping_calls_are_rejected(tmp_path):
    p, c = trial(tmp_path)
    with c.open() as stream:
        rows = list(csv.DictReader(stream))
    write(c, rows[:20] + rows[21:])
    with pytest.raises(ValueError, match="discontinuous"):
        identify(p, c)
    for row in rows:
        row["completed_monotonic_seconds"] = float(row["dispatch_monotonic_seconds"]) + .06
    write(c, rows)
    with pytest.raises(ValueError, match="overlapping"):
        identify(p, c)


@pytest.mark.parametrize("status", ["started", "failed", "review_required"])
def test_failed_recording_is_not_a_calibration_candidate(tmp_path, status):
    p, c = trial(tmp_path)
    (tmp_path / "recording.json").write_text('{"status":"' + status + '"}')
    with pytest.raises(ValueError, match="completed calibration"):
        identify(p, c)
