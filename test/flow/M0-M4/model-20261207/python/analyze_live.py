"""Independent exact-source analysis of the entire new, real Gazebo session."""
import bisect,csv,json,math,re
from pathlib import Path
import cv2,numpy as np,rosbag
from cv_bridge import CvBridge
ROOT=Path(__file__).resolve().parent
def load(n):return [json.loads(s) for s in (ROOT/n).read_text().splitlines() if s.strip()]
plan=json.loads((ROOT/'protocol-plan.json').read_text());specs={x['name']:x for x in plan['plans']}
raw=load('raw-reference.jsonl');pred=load('paired-results.jsonl');stages=load('stages.jsonl');events=load('topic-events.jsonl');commands=load('commands.jsonl')
refs=json.loads((ROOT/'unoccluded-references.json').read_text())
by={r['stamp_ns']:r for r in raw};assert len(by)==len(raw)
intervals=[]
for x in stages:
    if x['phase'].endswith('_end') and x['phase'][:-4] in specs:
        name=x['phase'][:-4];start=next(s for s in stages if s['phase']==name)
        intervals.append((name,start['sim'],x['sim'],start['wall'],x['wall']))
assert len(intervals)==len(specs),'Not all planned stages completed'
def phaseof(t):
    for n,a,b,_,_ in intervals:
        margin=.5 if specs[n]['kind']=='yaw_hold' else 1.
        if a+margin<=t<b-margin:return n
    return 'warmup_or_boundary'
def iou(a,b):
    if not a or not b:return 0.
    x,y,w,h=a;u,v,s,t=b
    inter=max(0,min(x+w,u+s)-max(x,u))*max(0,min(y+h,v+t)-max(y,v));union=w*h+s*t-inter
    return inter/union if union>0 else 0.
def area(b,w,h):return b[2]*b[3]/(w*h) if b else 0.
def clipped(b,w,h):return bool(b and (b[0]<=2 or b[1]<=2 or b[0]+b[2]>=w-2 or b[1]+b[3]>=h-2))
def percentile(v,p):
    if not v:return None
    v=sorted(v);k=(len(v)-1)*p;a=int(k);b=min(a+1,len(v)-1);return v[a]+(v[b]-v[a])*(k-a)
def distribution(v):return dict(n=len(v),median=percentile(v,.5),p95=percentile(v,.95),max=max(v) if v else None)
bridge=CvBridge();camera={};reconstructed=0
with rosbag.Bag(str(ROOT/'live.bag')) as bag:
    for _,msg,_ in bag.read_messages(topics=['/camera/image_raw']):
        stamp=msg.header.stamp.to_nsec();assert stamp not in camera,'Duplicate source image stamp'
        if stamp in by:
            r=dict(by[stamp]);assert r['seq']==msg.header.seq
        else:
            image=bridge.imgmsg_to_cv2(msg,'bgr8');b,g,red=cv2.split(image)
            mask=(((g.astype(np.int16)>red.astype(np.int16)+65)&(g.astype(np.int16)>b.astype(np.int16)+65)&(g>130)).astype(np.uint8))*255
            count=cv2.countNonZero(mask)
            r=dict(stamp_ns=stamp,seq=msg.header.seq,width=msg.width,height=msg.height,bbox=cv2.boundingRect(mask) if count>12 else None,
                bbox_any=cv2.boundingRect(mask) if count else None,green_pixels=count,monotonic=None,reconstructed_from_original_bag=True)
            reconstructed+=1
        r['phase']=phaseof(stamp/1e9);camera[stamp]=r
    topic_counts={n:v.message_count for n,v in bag.get_type_and_topic_info()[1].items()}
    bag_duration=bag.get_end_time()-bag.get_start_time()
assert len({p['source_stamp_ns'] for p in pred})==len(pred),'Repeated processing of same source frame'
rows=[];unpaired=[]
target_commands=[x for x in commands if x['kind']=='target'];ctimes=[x['after_sim'] for x in target_commands]
for p in pred:
    r=camera.get(p['source_stamp_ns'])
    if r is None:unpaired.append(p);continue
    assert r['seq']==p['source_seq']
    n=r['phase'];kind=specs[n]['kind'] if n in specs else 'boundary'
    ref=refs[n]['bbox'] if kind=='occlusion' else r['bbox'];truth='same_pose_unoccluded_reference' if kind=='occlusion' else 'visible_green_silhouette'
    top=max(p['detections'],key=lambda d:d['confidence']) if p['detections'] else None
    matches=[d for d in p['detections'] if d['class_id']==0 and iou(d['bbox'],ref)>=.5]
    correct=bool(top and top['class_id']==0 and iou(top['bbox'],ref)>=.5)
    gt_area=area(ref,r['width'],r['height']);pred_area=area(top['bbox'],r['width'],r['height']) if top else 0.
    low_support=r['green_pixels']<=12
    eligible=kind not in ['none','boundary'] and gt_area>.02 and not clipped(ref,r['width'],r['height']) and not low_support
    ci=bisect.bisect_right(ctimes,p['source_stamp_ns']/1e9)-1
    rows.append(dict(stamp_ns=p['source_stamp_ns'],source_seq=p['source_seq'],source_sim=p['source_stamp_ns']/1e9,phase=n,kind=kind,
        width=r['width'],height=r['height'],reference=ref,visible_reference=r['bbox'],reference_any=r.get('bbox_any'),reference_area=gt_area,truth_kind=truth,
        green_pixels=r['green_pixels'],visible_green_ratio=r['green_pixels']/refs[n]['green_pixels'] if kind=='occlusion' else None,
        low_reference_support=low_support,clipped=clipped(ref,r['width'],r['height']),eligible_large=eligible,
        top=top,detections=p['detections'],pred_area=pred_area,iou=iou(top['bbox'],ref) if top else 0.,correct=correct,any_correct=bool(matches),
        joint=bool(correct and top['confidence']>.8 and pred_area>.02),
        wrong_high_boxes=sum(d['confidence']>.8 and area(d['bbox'],r['width'],r['height'])>.02 and (d['class_id']!=0 or iou(d['bbox'],ref)<.5) for d in p['detections']) if ref else None,
        command=target_commands[ci] if ci>=0 else None,completion_age_sim=p['publish_sim']-p['source_stamp_ns']/1e9,
        observer_receive_to_debug_completion_ms=(p['monotonic']-r['monotonic'])*1000 if r.get('monotonic') else None))
def summarize(z):
    big=[r for r in z if r['eligible_large']];valid=[r for r in z if r['reference'] and not r['low_reference_support']]
    confidences=[r['top']['confidence'] for r in big if r['correct']]
    fail=[r for r in big if not r['joint']]
    longest=0;span_max=0.;run=[];previous_phase=None
    for r in sorted(big,key=lambda x:x['stamp_ns']):
        if r['phase']!=previous_phase or r['joint']:run=[]
        if not r['joint']:
            run.append(r);longest=max(longest,len(run));span_max=max(span_max,run[-1]['source_sim']-run[0]['source_sim'])
        previous_phase=r['phase']
    return dict(processed=len(z),valid_reference=len(valid),low_support_or_reference_unknown=sum(r['low_reference_support'] or r['reference'] is None for r in z),
        large_eligible=len(big),large_correct=sum(r['correct'] for r in big),large_joint=sum(r['joint'] for r in big),
        large_empty=sum(r['top'] is None for r in big),large_low_confidence=sum(bool(r['top'] and r['top']['confidence']<=.8) for r in big),
        large_wrong_top=sum(bool(r['top'] and not r['correct']) for r in big),
        large_predicted_area_too_small=sum(bool(r['correct'] and r['top']['confidence']>.8 and r['pred_area']<=.02) for r in big),
        large_wrong_high_boxes=sum(r['wrong_high_boxes'] or 0 for r in big),wrong_high_large_all_target_frames=sum(r['wrong_high_boxes'] or 0 for r in z),min_correct_large_confidence=min(confidences) if confidences else None,
        median_correct_large_confidence=percentile(confidences,.5),valid_ref_any_correct=sum(r['any_correct'] for r in valid),
        no_box_all=sum(r['top'] is None for r in z),max_consecutive_failed_large_outputs=longest,failed_output_span_sim=span_max,failures=fail)
published_stamps={r['stamp_ns'] for r in rows}
groups={}
for n in specs:
    z=[r for r in rows if r['phase']==n];value=summarize(z);r=[x for x in camera.values() if x['phase']==n]
    value.update(camera_frames=len(r),processed_source_frames=len(z),unprocessed_camera_frames=sum(x['stamp_ns'] not in published_stamps for x in r))
    raw_big=[]
    for x in r:
        reference=refs[n]['bbox'] if specs[n]['kind']=='occlusion' else x['bbox']
        if area(reference,x['width'],x['height'])>.02 and not clipped(reference,x['width'],x['height']) and x['green_pixels']>12:raw_big.append(x)
    value.update(camera_large_eligible=len(raw_big),camera_large_unprocessed=sum(x['stamp_ns'] not in published_stamps for x in raw_big))
    if specs[n]['kind']=='far':value['far_unknown_sources']=[x for x in z if x['reference'] is None or x['low_reference_support']]
    groups[n]=value
families={k:summarize([r for r in rows if r['kind']==k]) for k in ['near','far','occlusion','yaw_hold','yaw','pitch','roll','combined']}
negative=[r for r in rows if r['kind']=='none']
verified_empty=[r for r in negative if r['green_pixels']==0]
negative_summary=dict(processed=len(negative),empty=sum(r['top'] is None for r in negative),nonempty=sum(r['top'] is not None for r in negative),
    verified_empty_reference=len(verified_empty),false_detection_messages=sum(r['top'] is not None for r in verified_empty),
    unexpected_visible_target=sum(r['green_pixels']>12 for r in negative),uncertain_reference=sum(0<r['green_pixels']<=12 for r in negative),
    failures=[r for r in verified_empty if r['top'] is not None])
def rate(xs,key):
    v=[x[key] for x in xs if x.get(key) is not None]
    return (len(v)-1)/(max(v)-min(v)) if len(v)>1 and max(v)>min(v) else None
tracks=[e for e in events if e['kind']=='track'];det_events=[e for e in events if e['kind']=='det']
track_no_target=[]
for name,a,b,_,_ in intervals:
    if name=='no_target':track_no_target=[e for e in tracks if a+2<=e['sim']<b-1]
tracking=dict(messages=len(tracks),empty=sum(not t['tracks'] for t in tracks),no_target_after_2s_messages=len(track_no_target),
    no_target_after_2s_nonempty=sum(bool(t['tracks']) for t in track_no_target),
    note='Tracking messages have no source Header; arrival-ROS-time steady interval only, not exact image/identity truth.')
timings=[]
for line in (ROOT/'detector.log').read_text(errors='replace').splitlines():
    if 'M4_TIMING ' not in line:continue
    try:v=[float(x) for x in line.split('M4_TIMING ',1)[1].split()]
    except ValueError:continue
    if len(v)==9:timings.append(v)
metrics=dict(camera_observed_wall_hz=rate(raw,'monotonic'),detection_completion_wall_hz=rate(pred,'monotonic'),tracking_wall_hz=rate(tracks,'monotonic'),
    source_to_debug_completion_sim_seconds=distribution([r['completion_age_sim'] for r in rows]),
    camera_observer_receive_to_debug_completion_wall_ms=distribution([r['observer_receive_to_debug_completion_ms'] for r in rows if r['observer_receive_to_debug_completion_ms'] is not None]),
    core_timing_rows=timings,note='Simulation age and external observer wall interval are distinct. Debug completion follows original detection publication; observer interval is not physical acquisition-to-output wall latency.')
main_timings=[v for v in timings if phaseof(v[0])!='warmup_or_boundary']
metrics.update(core_inference_wall_ms=distribution([v[5]*1000 for v in main_timings]),
    core_receive_to_publish_wall_ms=distribution([v[7]*1000 for v in main_timings]),
    core_queue_wait_wall_ms=distribution([v[3]*1000 for v in main_timings]),
    core_source_to_publish_sim_seconds=distribution([v[2] for v in main_timings if v[2]>=0]),
    timing_definition='Verified original detector log: source, receive_age_sim, publish_age_sim, queued_wall, bridge_wall, inference_wall, publish_wall, receive_to_publish_wall, publish_monotonic.')
# Actual orientation observations are not capture-synchronized; retain that distinction.
def euler(q):
    x,y,z,w=q;return [math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1,min(1,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
def span(v):
    if not v:return None
    out=[v[0]]
    for a,b in zip(v,v[1:]):
        d=b-a
        while d>math.pi:d-=2*math.pi
        while d<-math.pi:d+=2*math.pi
        out.append(out[-1]+d)
    return math.degrees(max(out)-min(out))
states=load('model-state-observations.jsonl');coverage={}
for n,a,b,_,_ in intervals:
    z=[s for s in states if a<=s['observed_sim']<=b+.03]
    if z:
        angles=[euler(s['q']) for s in z];coverage[n]=dict(samples=len(z),x_range=[min(s['xyz'][0] for s in z),max(s['xyz'][0] for s in z)],
            yaw_span_deg=span([s[2] for s in angles]),roll_span_deg=span([s[0] for s in angles]),pitch_range_deg=[math.degrees(min(s[1] for s in angles)),math.degrees(max(s[1] for s in angles))])
overall=summarize([r for r in rows if r['phase']!='warmup_or_boundary' and r['kind']!='none'])
result=dict(scope=plan['scope'],model_sha256=json.loads((ROOT/'config.json').read_text())['before'][json.loads((ROOT/'config.json').read_text())['model']],
    plan=plan,groups=groups,families=families,overall=overall,no_target=negative_summary,tracking=tracking,runtime=metrics,actual_pose_observations=coverage,
    counts=dict(bag_camera=len(camera),observer_raw=len(raw),reconstructed_original_refs=reconstructed,published=len(pred),paired=len(rows),unpaired=len(unpaired)),unpaired=unpaired,
    topic_counts=topic_counts,bag_sim_duration=bag_duration,shutdown=json.loads((ROOT/'shutdown.json').read_text()),
    method='All raw camera source stamps checked from complete bag, exact stamp+seq pairing; fixed time margins; no confidence-based geometry or frame selection; empty/low/wrong/unknown/unprocessed frames preserved. Occlusion full boxes calibrated independently at identical static target pose.')
(ROOT/'live-results.json').write_text(json.dumps(result,indent=2))
(ROOT/'processed-results.json').write_text(json.dumps(rows,indent=2))
with (ROOT/'all-outputs.csv').open('w',newline='',encoding='utf-8-sig') as f:
    w=csv.writer(f);w.writerow(['source_sim','phase','kind','reference_area','green_pixels','visible_green_ratio','eligible_large','confidence','pred_area','iou','correct','any_correct','joint','completion_age_sim'])
    for r in rows:w.writerow([r['source_sim'],r['phase'],r['kind'],r['reference_area'],r['green_pixels'],r['visible_green_ratio'],r['eligible_large'],r['top']['confidence'] if r['top'] else '',r['pred_area'],r['iou'],r['correct'],r['any_correct'],r['joint'],r['completion_age_sim']])
selected={}
def select(r,tag):selected.setdefault(r['stamp_ns'],[]).append(tag)
for n in specs:
    z=[r for r in rows if r['phase']==n]
    if not z:continue
    select(z[len(z)//2],n+'_middle')
    select(min(z,key=lambda x:x['top']['confidence'] if x['top'] else -1),n+'_worst')
    for r in z:
        if (r['eligible_large'] and not r['joint']) or (r['kind']=='far' and (not r['any_correct'] or r['low_reference_support'])) or (r['kind']=='none' and r['top']):select(r,n+'_failure_or_uncertain')
(ROOT/'samples').mkdir(exist_ok=True);saved=[]
with rosbag.Bag(str(ROOT/'live.bag')) as bag:
    for topic,msg,_ in bag.read_messages(topics=['/camera/image_raw','/detector/debug_image']):
        stamp=msg.header.stamp.to_nsec()
        if stamp not in selected:continue
        kind='raw' if topic=='/camera/image_raw' else 'debug';path=ROOT/'samples'/('s%d_%s.png'%(stamp,kind))
        assert cv2.imwrite(str(path),bridge.imgmsg_to_cv2(msg,'bgr8'))
        saved.append(dict(file=path.relative_to(ROOT).as_posix(),source_stamp_ns=stamp,topic=topic,tags=selected[stamp]))
(ROOT/'samples/index.json').write_text(json.dumps(saved,indent=2))
(ROOT/'bag-check.json').write_text(json.dumps(dict(counts=topic_counts,duration_sim=bag_duration,all_camera_headers_checked=True,selected_raw_debug_images_read=True,saved_samples=len(saved)),indent=2))
print(json.dumps(dict(counts=result['counts'],overall={k:v for k,v in overall.items() if k!='failures'},families={n:{k:v for k,v in s.items() if k!='failures'} for n,s in families.items()},no_target=negative_summary),indent=2))
