import argparse, csv, json, math, sys, time, hashlib
from pathlib import Path

repo=Path(r'C:\Users\28399\Desktop\Gowin\Gowin')
sys.path.insert(0,str(repo/'tools'))
from test_extension import ExtensionTester, TelemetryParser, ExtensionProtocol, MODE_POINT_SERVO, save_csv_log

args=argparse.ArgumentParser()
args.add_argument('--rep',required=True)
args.add_argument('--seconds',type=float,default=8.)
opt=args.parse_args()
source_path=repo/'furuta_lqr_ctrl/src/j280_hw_top.v'
source_sha=hashlib.sha256(source_path.read_bytes()).hexdigest()
bitstream_path=repo/'furuta_lqr_ctrl/impl/pnr/furuta_lqr_ctrl.fs'
bitstream_sha=hashlib.sha256(bitstream_path.read_bytes()).hexdigest()
print(f'PRIMARY TRIAL {opt.rep}: source_sha256={source_sha}, bitstream_sha256={bitstream_sha}',flush=True)
t=ExtensionTester(port='COM9')
frames=[]
reason='duration'
start=None
convergence_start=None
if not t.connect(): raise SystemExit(1)
try:
    if not t.ensure_balance(): raise RuntimeError('No balance capture; no trajectory sent')
    # Confirm valid balance telemetry; never continue after a startup timeout.
    f=TelemetryParser.parse_line(t.read_line())
    if not f or f.state!=2: raise RuntimeError('Balance not confirmed')
    deadline=time.monotonic()+6.0
    synced=False
    while time.monotonic()<deadline:
        f=TelemetryParser.parse_line(t.read_line())
        if f and f.state==2 and abs(f.theta_deg)<=1 and f.raw_adc>=f.zero_offset-2 and f.pk2>=0 and f.dbg_v is not None and abs(f.dbg_v)<=10:
            synced=True
            print(f'SYNC adc={f.raw_adc} zr={f.zero_offset} pk2={f.pk2} arm_v={f.dbg_v}',flush=True)
            break
    if not synced: raise RuntimeError('No safe upward pole / low arm-speed phase; trajectory withheld')
    t.send_char('Z'); time.sleep(.01)
    t.ser.reset_input_buffer()
    start=time.time(); limit=time.monotonic()+opt.seconds
    t.send_raw(ExtensionProtocol.pack_traj_target(45.,1024,MODE_POINT_SERVO,feedforward=True))
    last_print=0
    while time.monotonic()<limit:
        f=TelemetryParser.parse_line(t.read_line())
        if not f: continue
        frames.append(f)
        elapsed=f.timestamp-start
        if convergence_start is None and f.pulse_cnt>=445:
            convergence_start=f.timestamp
            print(f'CONVERGENCE phase begins at {elapsed:.3f}s / {f.alpha_deg_precise:.2f} degrees',flush=True)
        if elapsed-last_print>=.2:
            if hashlib.sha256(source_path.read_bytes()).hexdigest()!=source_sha:
                reason='source_changed_during_trial'; break
            print(f'{elapsed:5.2f}s p={f.pulse_cnt:5d} adc={f.raw_adc} zr={f.zero_offset} th={f.theta_deg:3d} dz={f.dbg_dz} v={f.dbg_v} k3={f.pk3:4d} k4={f.pk4:4d} pwm={f.pwm_duty:4d}',flush=True)
            last_print=elapsed
        if f.state!=2 or not f.motor_en: reason='balance_lost'; break
        if f.soft_limit: reason='hardware_soft_limit'; break
        if f.pulse_cnt>667 or f.pulse_cnt < -167: reason='outside_[-15,60]_degrees'; break
        if convergence_start is None and abs(f.theta_deg)>=11: reason='startup_pole_tilt_at_11_degree_capture_limit'; break
        if convergence_start is not None and abs(f.theta_deg)>=5: reason='convergence_pole_tilt_not_below_5_degrees'; break
        if len(frames)>1 and elapsed>1 and f.dbg_v is not None and abs(f.dbg_v)>60: reason='arm_speed_above_60_degrees_per_second'; break
finally:
    t.close()

if not frames: raise RuntimeError('No valid trial data')
save_csv_log(str(repo/'logs'/f'mode1_pos45_primary_{opt.rep}.csv'),frames)
ts=[f.timestamp-start for f in frames]
pos=[f.alpha_deg_precise for f in frames]
err=[abs(p-45.) for p in pos]
settled=next((ts[i] for i in range(len(frames)) if ts[-1]-ts[i]>=1 and all(e<=.6 for e in err[i:])),None)
tail=frames[max(0,len(frames)-20):]
conv_frames=[f for f in frames if convergence_start is not None and f.timestamp>=convergence_start]
startup_frames=[f for f in frames if convergence_start is None or f.timestamp<convergence_start]
conv_theta_max=max((abs(f.theta_deg) for f in conv_frames),default=None)
metrics=dict(rep=opt.rep,stop_reason=reason,sample_count=len(frames),elapsed_s=ts[-1],
             source_sha256=source_sha,bitstream_sha256=bitstream_sha,
             final_deg=pos[-1],max_deg=max(pos),min_deg=min(pos),final_error_deg=err[-1],
             last_second_range_deg=[min(f.alpha_deg_precise for f in tail),max(f.alpha_deg_precise for f in tail)],
             settling_time_within_0_6_deg_s=settled,
             theta_max_deg=max(abs(f.theta_deg) for f in frames),
             startup_theta_max_deg=max((abs(f.theta_deg) for f in startup_frames),default=None),
             convergence_start_s=None if convergence_start is None else convergence_start-start,
             convergence_theta_max_deg=conv_theta_max,
             convergence_theta_below_5_pass=conv_theta_max is not None and conv_theta_max<5,
             theta_acceptance='Startup peak recorded; after first p>=445, require abs(TH)<5 degrees',
             theta_rms_deg=math.sqrt(sum(f.theta_deg**2 for f in frames)/len(frames)),
             balance_ratio_pct=100*sum(f.state==2 for f in frames)/len(frames),
             overall_pass=reason=='duration' and settled is not None and settled<=3 and conv_theta_max is not None and conv_theta_max<5)
path=repo/'logs'/f'mode1_pos45_primary_{opt.rep}.json'
path.write_text(json.dumps(metrics,indent=2,ensure_ascii=False),encoding='utf-8')
print(json.dumps(metrics,indent=2,ensure_ascii=False),flush=True)
raise SystemExit(0 if metrics['overall_pass'] else 2)
