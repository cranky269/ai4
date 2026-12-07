"""Continue weights-only fine tuning; selection sees validation only, never the test set."""
import os
os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG',':4096:8')
os.environ['YOLO_AUTOINSTALL']='false'
os.environ['YOLO_OFFLINE']='true'
os.environ['YOLO_CONFIG_DIR']=os.path.join(os.path.dirname(os.path.abspath(__file__)),'yolo-config')

from collections import defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import torch
import torchvision
import ultralytics
from ultralytics import YOLO
from ultralytics.utils import SETTINGS

ROOT=Path(__file__).resolve().parent
INITIAL_SHA='89a4d549992ab24945de451849608d50e117559eda2de3dddd500005830957c1'
BASELINE=None
RETENTION=None


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def check_test_lock():
    files=json.loads((ROOT/'locked-files.json').read_text(encoding='utf8'))
    for r in files:assert sha(Path(r['path']))==r['sha256'],r['path']
    return len(files)


def overlap(a,b):
    if b is None:return 0.0
    intersection=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union else 0.0


def evaluate(model,rows,device=0):
    result=[]
    for r in rows:
        image=cv2.imdecode(np.fromfile(r['image'],dtype=np.uint8),cv2.IMREAD_COLOR)
        assert image is not None and image.shape[:2]==(r['height'],r['width'])
        prediction=model.predict(image,device=device,imgsz=640,conf=.50,iou=.45,max_det=20,verbose=False)[0]
        boxes=[]
        for b,c,cl in zip(prediction.boxes.xyxy.tolist(),prediction.boxes.conf.tolist(),prediction.boxes.cls.tolist()):
            boxes.append(dict(box=b,confidence=c,class_id=int(cl),iou=overlap(b,r['bbox']),
                              area=(b[2]-b[0])*(b[3]-b[1])/(r['width']*r['height'])))
        matches=[b for b in boxes if b['class_id']==0 and b['iou']>=.5]
        top=max(boxes,key=lambda b:b['confidence']) if boxes else None
        group='negative' if r['bbox'] is None else ('near' if r['area']>.02 else 'small')
        result.append(dict(name=r['name'],background=r['background'],cohort=r['cohort'],rotation_kind=r.get('rotation_kind'),group=group,boxes=boxes,
                           correct=bool(matches),high_correct=any(b['confidence']>.8 for b in matches),
                           matched_confidence=max((b['confidence'] for b in matches),default=0),
                           top_joint=bool(top and top['class_id']==0 and top['iou']>=.5 and top['confidence']>.8 and top['area']>.02)))
    summary={}
    for group in ['near','small','negative']:
        subset=[r for r in result if r['group']==group]
        summary[group]=dict(frames=len(subset),correct=sum(r['correct'] for r in subset),
                           high_correct=sum(r['high_correct'] for r in subset),top_joint=sum(r['top_joint'] for r in subset),
                           frames_with_boxes=sum(bool(r['boxes']) for r in subset),
                           wrong_high_boxes=sum(sum(b['confidence']>.8 and b['area']>.02 and (b['class_id']!=0 or b['iou']<.5) for b in r['boxes']) for r in subset))
    summary['near']['mean_matched_confidence']=sum(r['matched_confidence'] for r in result if r['group']=='near')/max(summary['near']['frames'],1)
    summary['cohorts']={}
    for cohort in sorted({r['cohort'] for r in result}):
        z=[r for r in result if r['cohort']==cohort and r['group']=='near']
        summary['cohorts'][cohort]=dict(frames=len(z),correct=sum(r['correct'] for r in z),
            top_joint=sum(r['top_joint'] for r in z),
            mean_matched_confidence=sum(r['matched_confidence'] for r in z)/max(len(z),1))
    for key,subset in [('far_new',[r for r in result if r['cohort']=='extra_far']),
                       ('old_far',[r for r in result if r['cohort']=='existing' and r['group']=='small'])]:
        summary[key]=dict(frames=len(subset),correct=sum(r['correct'] for r in subset),
            mean_matched_confidence=sum(r['matched_confidence'] for r in subset)/max(len(subset),1))
    ar=[r for r in result if r['cohort']=='attitude']
    summary['attitude']=dict(frames=len(ar),correct=sum(r['correct'] for r in ar),top_joint=sum(r['top_joint'] for r in ar),
        mean_matched_confidence=sum(r['matched_confidence'] for r in ar)/max(len(ar),1),
        min_matched_confidence=min((r['matched_confidence'] for r in ar),default=0))
    summary['attitude_kinds']={k:dict(frames=len([r for r in ar if r['rotation_kind']==k]),top_joint=sum(r['top_joint'] for r in ar if r['rotation_kind']==k)) for k in sorted({r['rotation_kind'] for r in ar})}
    return dict(summary=summary,rows=result)


_evaluate_native=evaluate
def evaluate(model,rows,device=0):
    out=_evaluate_native(model,rows,device)
    names={r['name'] for r in rows if r['bbox'] and r['area']<.0003}
    z=[r for r in out['rows'] if r['name'] in names]
    out['summary']['tiny_native']=dict(n=len(z),correct=sum(r['correct'] for r in z),mean_confidence=sum(r['matched_confidence'] for r in z)/max(len(z),1))
    return out

def safe(s):
    return (s['cohorts']['existing']['top_joint']>=BASELINE['cohorts']['existing']['top_joint']
        and s['cohorts']['new_clear']['top_joint']>=BASELINE['cohorts']['new_clear']['top_joint']
        and s['cohorts']['new_occluded']['top_joint']>=BASELINE['cohorts']['new_occluded']['top_joint']
        and s['cohorts']['new_occluded']['mean_matched_confidence']>=BASELINE['cohorts']['new_occluded']['mean_matched_confidence']-.02
        and s['old_far']['correct']>=BASELINE['old_far']['correct']
        and s['far_new']['correct']>=BASELINE['far_new']['correct']
        and s['attitude']['top_joint']==BASELINE['attitude']['top_joint']
        and s['attitude']['min_matched_confidence']>=.85
        and s['tiny_native']['correct']>=BASELINE['tiny_native']['correct']
        and s['negative']['frames_with_boxes']==0
        and sum(s[g]['wrong_high_boxes'] for g in ['near','small','negative'])==0)


def rank(s):
    return (safe(s),s['tiny_native']['correct'],s['far_new']['correct'],s['tiny_native']['mean_confidence'],s['far_new']['mean_matched_confidence'],s['attitude']['min_matched_confidence'])


def main():
    global BASELINE,RETENTION
    SETTINGS.update({key:False for key in ['sync','hub','wandb','clearml','comet','dvc','mlflow','neptune','raytune','tensorboard'] if key in SETTINGS})
    assert sha(ROOT/'initial.pt')==INITIAL_SHA
    assert torch.cuda.is_available(),'GPU environment not ready'
    assert not (ROOT/'runs/tiny-teacher-retention').exists(),'Preserve existing run; do not overwrite'
    locked=check_test_lock()
    rows=json.loads((ROOT/'val-rows.json').read_text(encoding='utf8'))
    assert all(r['split']=='val' for r in rows)
    torch.set_num_threads(4);cv2.setNumThreads(1)
    torch.backends.cuda.matmul.allow_tf32=False
    (ROOT/'environment.json').write_text(json.dumps(dict(python=__import__('sys').version,torch=torch.__version__,
        torchvision=torchvision.__version__,ultralytics=ultralytics.__version__,opencv=cv2.__version__,
        gpu=torch.cuda.get_device_name(0),cuda=torch.version.cuda,locked_test_files=locked),indent=2),encoding='utf8')
    probe=YOLO(str(ROOT/'initial.pt'))
    initial=evaluate(probe,rows)
    (ROOT/'validation-initial.json').write_text(json.dumps(initial,indent=2),encoding='utf8')
    BASELINE=initial['summary']
    RETENTION=BASELINE
    best=dict(epoch=0,path=str(ROOT/'initial.pt'),sha256=INITIAL_SHA,summary=initial['summary'])
    (ROOT/'selection.json').write_text(json.dumps(best,indent=2),encoding='utf8')
    del probe;torch.cuda.empty_cache()
    from tiny_teacher_loss import install_teacher,preflight
    install_teacher(ROOT/'far-teacher.pt',ROOT/'teacher-telemetry.jsonl')
    preflight(ROOT)
    last_improved=0;consecutive=0;processed=set()
    (ROOT/'validation-epochs').mkdir(exist_ok=True)
    (ROOT/'improved-checkpoints').mkdir(exist_ok=True)

    def on_ready(trainer):
        parameters={name:dict(shape=list(p.shape),trainable=p.requires_grad) for name,p in trainer.model.named_parameters()}
        (ROOT/'trainable-parameters.json').write_text(json.dumps(dict(parameters=parameters,
            trainable_count=sum(p.numel() for p in trainer.model.parameters() if p.requires_grad),
            total_count=sum(p.numel() for p in trainer.model.parameters())),indent=2),encoding='utf8')

    def after_save(trainer):
        nonlocal best,last_improved,consecutive
        epoch=int(trainer.epoch)+1
        if epoch in processed:return
        processed.add(epoch)
        evaluator=YOLO(str(trainer.last))
        outcome=evaluate(evaluator,rows)
        del evaluator;torch.cuda.empty_cache()
        s=outcome['summary']
        (ROOT/'validation-epochs'/f'epoch-{epoch:03d}.json').write_text(json.dumps(outcome,indent=2),encoding='utf8')
        if safe(s) and rank(s)>rank(best['summary']):
            destination=ROOT/'improved-checkpoints'/f'epoch-{epoch:03d}.pt'
            assert not destination.exists()
            shutil.copyfile(str(trainer.last),destination)
            best=dict(epoch=epoch,path=str(destination),sha256=sha(destination),summary=s)
            temporary=ROOT/'selection.tmp'
            temporary.write_text(json.dumps(best,indent=2),encoding='utf8')
            temporary.replace(ROOT/'selection.json')
            last_improved=epoch
        strong=safe(s) and s['attitude']['min_matched_confidence']>=.85 and s['tiny_native']['correct']>=BASELINE['tiny_native']['correct']+1 and s['far_new']['correct']>=BASELINE['far_new']['correct']+1
        consecutive=consecutive+1 if strong else 0
        record=dict(epoch=epoch,summary=s,best_epoch=best['epoch'],strong_goal_streak=consecutive)
        with (ROOT/'validation-history.jsonl').open('a',encoding='utf8') as f:f.write(json.dumps(record)+'\n')
        print('CONFIDENCE_VALIDATION',json.dumps(record),flush=True)
        if epoch>=4 and consecutive>=2:
            trainer.stop=True
            print('STOP: validation goal stable for two epochs',flush=True)
        elif epoch>=10 and epoch-last_improved>=8:
            trainer.stop=True
            print('STOP: validation metric stopped improving',flush=True)

    model=YOLO(str(ROOT/'initial.pt'))
    model.ckpt={'model':model.model}
    model.add_callback('on_pretrain_routine_end',on_ready)
    model.add_callback('on_model_save',after_save)
    import ultralytics.data.utils as data_utils
    data_utils.check_font=lambda *a,**k:'C:/Windows/Fonts/arial.ttf'
    model.train(data=str(ROOT/'train-data.yaml'),epochs=6,batch=4,nbs=16,imgsz=640,device=0,workers=0,
                project=str(ROOT/'runs'),name='tiny-teacher-retention',freeze=10,optimizer='AdamW',lr0=.00001,lrf=.1,
                warmup_epochs=0,warmup_bias_lr=0,seed=120707,deterministic=True,mosaic=0,mixup=0,degrees=0,
                scale=.05,translate=.03,hsv_h=0,hsv_s=.02,hsv_v=.08,amp=False,plots=False,
                close_mosaic=0,save=True,val=True,split='val',verbose=False,patience=1000,resume=False)
    assert check_test_lock()==locked
    assert sha(ROOT/'initial.pt')==INITIAL_SHA
    (ROOT/'training-complete.json').write_text(json.dumps(dict(best=best,processed_epochs=sorted(processed),
        locked_test_files_unchanged=locked,selected_validation_safe=safe(best['summary']),test_images_used_in_training=False,selection='validation only',
        image_augmentation_note='Training-only frozen old teacher guides correct tiny-target P3 positive logits with Bernoulli KL; no inference teacher or confidence scaling; tests remain untrained known regression. Raw former rotation test is locked, never used in training. Inference architecture/settings unchanged; no confidence multipliers.',
        wall=time.time()),indent=2),encoding='utf8')
    print('TRAINING_COMPLETE_TEST_UNCHANGED',json.dumps(best),flush=True)


if __name__=='__main__':main()
