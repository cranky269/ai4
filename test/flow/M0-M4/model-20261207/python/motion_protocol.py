# Appended to the previously verified raw-camera observer; never imported by M4.
from gazebo_msgs.msg import ModelStates
from tf.transformations import quaternion_from_euler

plans=[dict(name='near_motion',kind='near',duration=20)]
plans += [dict(name='far_%03d'%x,kind='far',distance=x,yaw_base=y,duration=14)
          for x,y in [(50,.12),(90,-.18),(130,.28),(150,-.20),(170,.32)]]
plans += [dict(name='partial_occlusion_%03d'%x,kind='occlusion',angle=x,duration=18) for x in [0,30,60]]
plans += [dict(name='yaw_hold_%03d'%v,kind='yaw_hold',angle=v,duration=4) for v in range(0,361,30)]
plans += [dict(name='yaw_slow_360',kind='yaw',turns=1,duration=60),dict(name='yaw_fast_720',kind='yaw',turns=2,duration=24),
          dict(name='pitch_pm60',kind='pitch',duration=40),dict(name='roll_360',kind='roll',duration=60),
          dict(name='combined_360_tilt35',kind='combined',duration=60),dict(name='no_target',kind='none',duration=16),
          dict(name='reentry',kind='near',duration=18)]
command_log=(ROOT/'commands.jsonl').open('w',buffering=1)
state_log=(ROOT/'model-state-observations.jsonl').open('w',buffering=1)
last_state=[0.]
def state_cb(msg):
    now=time.monotonic()
    if now-last_state[0]<.045 or 'target_uav' not in msg.name:return
    last_state[0]=now;p=msg.pose[msg.name.index('target_uav')]
    state_log.write(json.dumps(dict(observed_monotonic=now,observed_sim=rospy.Time.now().to_sec(),xyz=[p.position.x,p.position.y,p.position.z],
      q=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w],timestamp_note='Observer ROS time; ModelStates has no capture Header.'))+'\n')
subs.append(rospy.Subscriber('/gazebo/model_states',ModelStates,state_cb,queue_size=2))
original_states={n:get(n,'world') for n in ['target_uav','capture_camera']+['capture_pole_'+str(i) for i in range(4)]}
assert all(x.success for x in original_states.values())
TARGET_Z=1.44
references={}

def target(values,verify=False):
    x,y,z,roll,pitch,yaw,progress=values;before=rospy.Time.now().to_sec()
    pose('target_uav',x,y,z,roll,pitch,yaw)
    item=dict(kind='target',phase=phase[0],before_sim=before,after_sim=rospy.Time.now().to_sec(),wall=time.time(),monotonic=time.monotonic(),
        xyz=[x,y,z],roll_deg=math.degrees(roll),pitch_deg=math.degrees(pitch),yaw_deg=math.degrees(yaw),unwrapped_progress_deg=progress)
    if verify:
        actual=get('target_uav','world');assert actual.success
        q=quaternion_from_euler(roll,pitch,yaw);p=actual.pose.orientation;qa=[p.x,p.y,p.z,p.w]
        dot=abs(sum(a*b for a,b in zip(q,qa)));assert dot>.999999
        position=[actual.pose.position.x,actual.pose.position.y,actual.pose.position.z]
        error=max(abs(a-b) for a,b in zip(position,[x,y,z]));assert error<1e-4
        item.update(verified_orientation=qa,quaternion_abs_dot=dot,position_error=error)
    command_log.write(json.dumps(item)+'\n')

def watchdog():
    if rospy.is_shutdown() or (ROOT/'abort.request').exists():raise RuntimeError('Stop requested')
    if last[0] and time.monotonic()-last[0]['monotonic']>12:raise RuntimeError('Camera stalled')
    if last_det[0] and time.monotonic()-last_det[0]>18:raise RuntimeError('Detection stream stalled; preserve failure')

def fresh(after):
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        watchdog();r=last[0]
        if r and r['stamp_ns']/1e9>after+.7:return dict(r)
        time.sleep(.1)
    raise TimeoutError('No new camera image after pose command')

def state_for(spec,u):
    f=max(0,min(u/spec['duration'],1));kind=spec['kind'];x=10.2;y=0;z=TARGET_Z;roll=pitch=yaw=progress=0.
    if kind=='near':
        x=9.8+.5*math.sin(.24*u+.2);y=.16*math.sin(.36*u+.1);z+=.02*math.cos(.29*u+.2)
        roll=.05*math.sin(.2*u);pitch=.07*math.cos(.26*u);yaw=.30+.23*math.sin(.31*u)
    elif kind=='far':
        x=spec['distance'];y=.014*x*math.sin(2*math.pi*f+.4);z+=.003*x*math.cos(2*math.pi*f+.7)
        roll=.06*math.sin(2*math.pi*f);pitch=.07*math.cos(2*math.pi*f);yaw=spec['yaw_base']+.12*math.sin(2*math.pi*f+.2)
    elif kind=='occlusion':x=9.8;yaw=math.radians(spec['angle'])
    elif kind=='yaw_hold':yaw=math.radians(spec['angle']);progress=spec['angle']
    elif kind=='yaw':progress=360*spec['turns']*f;yaw=math.radians(progress)
    elif kind=='pitch':pitch=math.radians(60)*math.sin(2*math.pi*f);progress=math.degrees(pitch)
    elif kind=='roll':progress=360*f;roll=math.radians(progress)
    elif kind=='combined':
        progress=360*f;yaw=math.radians(progress);roll=math.radians(35)*math.sin(2*math.pi*u/40);pitch=math.radians(35)*math.sin(2*math.pi*u/30)
    elif kind=='none':x=-20
    return [x,y,z,roll,pitch,yaw,progress]

def calibrate_occlusion(spec):
    name='reference_'+spec['name'];poles('clean');target(state_for(spec,0),True);mark(name)
    after=rospy.Time.now().to_sec();samples=[];seen=set();deadline=time.monotonic()+30
    while time.monotonic()<deadline and len(samples)<3:
        row=fresh(after)
        if row['stamp_ns'] not in seen and row['bbox']:
            samples.append(row);seen.add(row['stamp_ns'])
        after=row['stamp_ns']/1e9
    assert len(samples)==3,'Unoccluded reference unavailable; do not invent full box'
    boxes=np.array([r['bbox'] for r in samples],dtype=float);spread=float(np.ptp(boxes,axis=0).max())
    ref=dict(bbox=np.median(boxes,axis=0).tolist(),green_pixels=float(np.median([r['green_pixels'] for r in samples])),
        area=float(np.median(boxes[:,2]*boxes[:,3]))/(1920*1080),samples=samples,spread_pixels=spread,
        valid=spread<=2.,method='Independent actual unoccluded source images at identical fixed target pose; never YOLO boxes.')
    assert ref['valid'],'Unstable full reference: preserve and stop rather than guess'
    references[spec['name']]=ref
    (ROOT/'unoccluded-references.json').write_text(json.dumps(references,indent=2))
    mark(name+'_end')

status='failed'
try:
    deadline=time.monotonic()+45
    while (first[0] is None or info[0] is None) and time.monotonic()<deadline:time.sleep(.2)
    assert first[0] and info[0] and (info[0]['width'],info[0]['height'])==(1920,1080)
    pose('capture_camera',0,0,1.3);poles('clean');target([10.2,0,TARGET_Z,0,0,0,0],True)
    ref=fresh(rospy.Time.now().to_sec())
    assert ref['bbox'],'Initial geometric centering reference missing'
    TARGET_Z+=(ref['bbox'][1]+ref['bbox'][3]/2-info[0]['K'][5])*10.2/info[0]['K'][4]
    target([10.2,0,TARGET_Z,0,0,0,0],True);fresh(rospy.Time.now().to_sec())
    (ROOT/'protocol-plan.json').write_text(json.dumps(dict(plans=plans,base_target_z=TARGET_Z,camera=info[0],
      scope='Fresh native camera-only kinematic Gazebo stream using existing tele10 camera/source mesh, not full team M0/PX4 flight.',
      settings=dict(conf=.5,imgsz=640,ort_intra=1,ort_inter=1),
      denominator='All processed independent reference boxes>2%, including empty detections. Raw unprocessed/unknown frames reported separately. Static occlusion uses full unoccluded reference at fixed identical pose.',
      timing='Simulation-time durations; fixed 1s phase margins, .5s yaw-hold margins. Continuous pose labels are command/observer-associated, not hardware-synchronized.',
      no_score_based_geometry=True,far_reference_min_green_pixels=13),indent=2))
    ready_deadline=time.monotonic()+90
    while time.monotonic()<ready_deadline:
        f=ROOT/'paired-results.jsonl'
        if f.exists() and len(f.read_text().splitlines())>=3 and last_det[0]:break
        time.sleep(.2)
    else:raise RuntimeError('No detector warmup output')
    (ROOT/'detector-warmup.json').write_text(json.dumps(dict(ready=True,criterion='3 published results including empty, never confidence-dependent',sim=rospy.Time.now().to_sec(),wall=time.time()),indent=2))
    for spec in plans:
        watchdog();kind=spec['kind']
        if kind=='occlusion':calibrate_occlusion(spec)
        else:poles('poles' if spec['name'] in ['no_target','reentry'] else 'clean')
        target(state_for(spec,0),True)
        if kind=='occlusion':pose('capture_pole_1',6.5,0,1.4)
        mark(spec['name']);start=rospy.Time.now().to_sec();wallstart=time.monotonic();lastclock=start;lastadvance=wallstart
        while True:
            watchdog();now=rospy.Time.now().to_sec();u=now-start
            if now>lastclock:lastclock=now;lastadvance=time.monotonic()
            if time.monotonic()-lastadvance>10 or time.monotonic()-wallstart>spec['duration']*4+30:raise RuntimeError('Simulation time stalled or resource contention too severe')
            if u>=spec['duration']:break
            target(state_for(spec,u))
            if kind=='occlusion':
                y=.15*math.sin(2*math.pi*u/spec['duration']);pose('capture_pole_1',6.5,y,1.4)
                command_log.write(json.dumps(dict(kind='occluder',phase=phase[0],after_sim=rospy.Time.now().to_sec(),xyz=[6.5,y,1.4]))+'\n')
            time.sleep(.1)
        target(state_for(spec,spec['duration']),True);mark(spec['name']+'_end')
    mark('complete');status='completed'
    (ROOT/'motion-complete.json').write_text(json.dumps(dict(status=status,raw_count=count[0],first=first[0],last=last[0],plan=plans),indent=2))
finally:
    restored={}
    for name,old in original_states.items():
        try:
            result=put(ModelState(model_name=name,reference_frame='world',pose=old.pose,twist=old.twist));restored[name]=bool(result.success)
        except Exception as exc:restored[name]=repr(exc)
    (ROOT/'restoration.json').write_text(json.dumps(restored,indent=2))
    for sub in subs:sub.unregister()
    time.sleep(.5)
    with lock:
        closing[0]=True;raw.close();events.close()
    stages.close();command_log.close();state_log.close()
    assert all(v is True for v in restored.values()),'Owned model restoration failed'
