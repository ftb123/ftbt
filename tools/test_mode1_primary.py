import argparse, csv, json, math, sys, time, hashlib
from pathlib import Path

repo=Path(r'C:\Users\28399\Desktop\Gowin\Gowin')
sys.path.insert(0,str(repo/'tools'))
from test_extension import ExtensionTester, TelemetryParser, ExtensionProtocol, MODE_POINT_SERVO, MODE_SELF_BALANCE, save_csv_log

args=argparse.ArgumentParser()
args.add_argument('--port',default=None,help='Serial port; auto-detect when omitted')
args.add_argument('--rep',required=True)
args.add_argument('--seconds',type=float,default=8.)
args.add_argument('--position-only',action='store_true',help='Evaluate final hold within +/-0.6 deg; record tilt and settling time without acceptance limits')
args.add_argument('--hold-seconds',type=float,default=5.,help='Final position hold observation window (at least 1 second)')
args.add_argument('--zero-hold-at',type=float,help='Diagnostic F toggle time; requires the diagnostic bitstream')
args.add_argument('--zero-resume-at',type=float,help='Second diagnostic F toggle time')
args.add_argument('--linear-at',type=float,help='G toggle to linear position feedback')
args.add_argument('--shaped-at',type=float,help='G toggle back to baseline position shaping')
args.add_argument('--position-default-profile',default='166_shaped',help='Label for diagnostic G=0')
args.add_argument('--position-test-profile',default='linear_x1',help='Label for diagnostic G=1')
opt=args.parse_args()
if opt.zero_hold_at is not None and not (0<opt.zero_hold_at<opt.seconds):
    args.error('--zero-hold-at must be inside the trial')
if opt.zero_resume_at is not None and (opt.zero_hold_at is None or not(opt.zero_hold_at<opt.zero_resume_at<opt.seconds)):
    args.error('--zero-resume-at must follow --zero-hold-at inside the trial')
if opt.linear_at is not None and not(0<opt.linear_at<opt.seconds):
    args.error('--linear-at must be inside the trial')
if opt.shaped_at is not None and (opt.linear_at is None or not(opt.linear_at<opt.shaped_at<opt.seconds)):
    args.error('--shaped-at must follow --linear-at inside the trial')
if opt.position_only and (opt.hold_seconds<1 or opt.hold_seconds>opt.seconds):
    args.error('--hold-seconds must be between 1 and --seconds')
source_path=repo/'furuta_lqr_ctrl/src/j280_hw_top.v'
source_sha=hashlib.sha256(source_path.read_bytes()).hexdigest()
bitstream_path=repo/'furuta_lqr_ctrl/impl/pnr/furuta_lqr_ctrl.fs'
bitstream_sha=hashlib.sha256(bitstream_path.read_bytes()).hexdigest()
print(f'PRIMARY TRIAL {opt.rep}: source_sha256={source_sha}, bitstream_sha256={bitstream_sha}',flush=True)
t=ExtensionTester(port=opt.port)
frames=[]
reason='duration'
start=None
convergence_start=None
diagnostic_events=[]
position_events=[]
if not t.connect(): raise SystemExit(1)
try:
    # A stopped previous trial can retain Mode 1 in the top-level mode latch.
    # Select the frozen self-balance mode before startup, without changing its gains.
    t.send_char('0')
    t.send_raw(ExtensionProtocol.pack_traj_target(0.,1024,MODE_SELF_BALANCE,feedforward=False))
    time.sleep(.15)
    t.ser.reset_input_buffer()
    if not t.ensure_balance(zero_after_balance=False): raise RuntimeError('No balance capture; no trajectory sent')
    # Confirm valid balance telemetry; never continue after a startup timeout.
    f=TelemetryParser.parse_line(t.read_line())
    if not f or f.state!=2: raise RuntimeError('Balance not confirmed')
    deadline=time.monotonic()+6.0
    synced=False
    while time.monotonic()<deadline:
        f=TelemetryParser.parse_line(t.read_line())
        if f and f.state==2 and f.motor_en==1 and abs(f.theta_deg)<=1 and abs(f.raw_adc-f.zero_offset)<=12 and f.pk2>=0 and f.dbg_v is not None and abs(f.dbg_v)<=6:
            synced=True
            print(f'SYNC adc={f.raw_adc} zr={f.zero_offset} pk2={f.pk2} arm_v={f.dbg_v}',flush=True)
            break
    if not synced: raise RuntimeError('No safe upward pole / low arm-speed phase; trajectory withheld')
    origin_before_zero=dict(pulse_cnt=f.pulse_cnt,arm_deg_from_swingup_start=f.alpha_deg_precise,
                            raw_adc=f.raw_adc,zero_offset=f.zero_offset,arm_velocity_deg_s=f.dbg_v)
    print(f'ORIGIN before final Z: p={f.pulse_cnt}, angle_from_swingup_start={f.alpha_deg_precise:.2f} degrees',flush=True)
    t.send_char('Z'); time.sleep(.01)
    t.ser.reset_input_buffer()
    start=time.time(); limit=time.monotonic()+opt.seconds
    t.send_raw(ExtensionProtocol.pack_traj_target(45.,1024,MODE_POINT_SERVO,feedforward=True))
    last_print=0
    last_frame=time.monotonic()
    while time.monotonic()<limit:
        f=TelemetryParser.parse_line(t.read_line())
        if not f:
            if time.monotonic()-last_frame>.75:
                reason='telemetry_timeout'; break
            continue
        last_frame=time.monotonic()
        frames.append(f)
        elapsed=f.timestamp-start
        if opt.zero_hold_at is not None and not diagnostic_events and elapsed>=opt.zero_hold_at:
            t.send_char('F'); diagnostic_events.append(dict(elapsed_s=elapsed,zero_hold_requested=True))
            print(f'PHASE zero hold requested at {elapsed:.3f}s',flush=True)
        elif opt.zero_resume_at is not None and len(diagnostic_events)==1 and elapsed>=opt.zero_resume_at:
            t.send_char('F'); diagnostic_events.append(dict(elapsed_s=elapsed,zero_hold_requested=False))
            print(f'PHASE zero resume requested at {elapsed:.3f}s',flush=True)
        if diagnostic_events:
            event=diagnostic_events[-1]
            if 'ack_elapsed_s' not in event:
                reported_hold=bool(int(f.dbg_fl or '0',16)&128)
                if reported_hold==event['zero_hold_requested']:
                    event['ack_elapsed_s']=elapsed
                elif elapsed-event['elapsed_s']>.5:
                    reason='diagnostic_toggle_not_acknowledged'; break
        if opt.linear_at is not None and not position_events and elapsed>=opt.linear_at:
            t.send_char('G'); position_events.append(dict(elapsed_s=elapsed,linear_position_requested=True))
            position_events[-1]['profile']=opt.position_test_profile
            print(f'PHASE {opt.position_test_profile} requested at {elapsed:.3f}s',flush=True)
        elif opt.shaped_at is not None and len(position_events)==1 and elapsed>=opt.shaped_at:
            t.send_char('G'); position_events.append(dict(elapsed_s=elapsed,linear_position_requested=False))
            position_events[-1]['profile']=opt.position_default_profile
            print(f'PHASE {opt.position_default_profile} requested at {elapsed:.3f}s',flush=True)
        if position_events:
            event=position_events[-1]
            if 'ack_elapsed_s' not in event:
                reported_linear=bool(int(f.dbg_fl or '0',16)&64)
                if reported_linear==event['linear_position_requested']:
                    event['ack_elapsed_s']=elapsed
                elif elapsed-event['elapsed_s']>.5:
                    reason='position_toggle_not_acknowledged'; break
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
        if not opt.position_only:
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
             port=t.port,
             startup_mode='Mode 0 selected explicitly before swing-up',
             origin_before_zero=origin_before_zero,
             diagnostic_events=diagnostic_events,
             position_events=position_events,
             position_profiles=dict(default=opt.position_default_profile,test=opt.position_test_profile),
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
if opt.position_only:
    hold=[f for f in frames if f.timestamp>=frames[-1].timestamp-opt.hold_seconds]
    hold_errors=[abs(f.alpha_deg_precise-45.) for f in hold]
    hold_span=hold[-1].timestamp-hold[0].timestamp
    metrics.update(acceptance=f'Position only: final {opt.hold_seconds:g} seconds: all telemetry samples within +/-0.6 degrees; no settling-time or tilt acceptance limit',
                   theta_acceptance='Recorded only; hardware balance-state and arm-limit protection retained',
                   final_hold_requested_s=opt.hold_seconds,
                   final_hold_span_s=hold_span,
                   final_hold_range_deg=[min(f.alpha_deg_precise for f in hold),max(f.alpha_deg_precise for f in hold)],
                   final_hold_max_error_deg=max(hold_errors),
                   overall_pass=reason=='duration' and hold_span>=opt.hold_seconds-.1 and max(hold_errors)<=.6)
path=repo/'logs'/f'mode1_pos45_primary_{opt.rep}.json'
path.write_text(json.dumps(metrics,indent=2,ensure_ascii=False),encoding='utf-8')
print(json.dumps(metrics,indent=2,ensure_ascii=False),flush=True)
raise SystemExit(0 if metrics['overall_pass'] else 2)
