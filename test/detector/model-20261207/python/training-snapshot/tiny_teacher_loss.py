"""Training-process-only positive tiny-target knowledge retention.

The teacher never becomes part of the saved student or inference architecture.
"""
from pathlib import Path
import json
import torch
import torch.nn.functional as F
from ultralytics import YOLO
from ultralytics.nn.tasks import DetectionModel

TEACHER=None
ORIGINAL_LOSS=DetectionModel.loss
LOG=None
CALLS=0
LAST={}

def wrapped_loss(self,batch,preds=None):
    global CALLS,LAST
    if not self.training or not torch.is_grad_enabled():return ORIGINAL_LOSS(self,batch,preds)
    if preds is None:preds=self.forward(batch['img'])
    base,items=ORIGINAL_LOSS(self,batch,preds)
    raw=preds['one2many'] if 'one2many' in preds else preds
    logits=raw['scores'];assert logits.shape[1]==1
    bboxes=batch['bboxes'];indices=batch['batch_idx'].view(-1).long()
    tiny=bboxes[:,2]*bboxes[:,3]<.0003
    eligible=indices[tiny].unique().tolist()
    LAST=dict(eligible_images=len(eligible),anchors=0,kl=0.)
    if not eligible:return base,items
    with torch.no_grad():
        teacher_out=TEACHER(batch['img'][eligible])
        assert isinstance(teacher_out,tuple)
        decoded=teacher_out[0];assert decoded.shape[1]==5 and decoded.shape[-1]==logits.shape[-1]
        probability=decoded[:,4,:]
    h,w=batch['img'].shape[-2:]
    first_scale=raw['feats'][0].shape[-2]*raw['feats'][0].shape[-1]
    terms=[];count=0
    for local,batch_index in enumerate(eligible):
        gt=bboxes[(indices==batch_index)&tiny]
        gt=gt*gt.new_tensor([w,h,w,h]);gt=torch.cat((gt[:,:2]-gt[:,2:]/2,gt[:,:2]+gt[:,2:]/2),1)
        xywh=decoded[local,:4,:].T
        boxes=torch.cat((xywh[:,:2]-xywh[:,2:]/2,xywh[:,:2]+xywh[:,2:]/2),1)
        left=torch.maximum(boxes[:,None,:2],gt[None,:,:2]);right=torch.minimum(boxes[:,None,2:],gt[None,:,2:])
        inter=(right-left).clamp_min(0).prod(-1)
        ba=(boxes[:,2:]-boxes[:,:2]).clamp_min(0).prod(-1)[:,None]
        ga=(gt[:,2:]-gt[:,:2]).clamp_min(0).prod(-1)[None,:]
        overlap=(inter/(ba+ga-inter).clamp_min(1e-6)).max(1).values
        target=probability[local].detach();student_probability=logits[batch_index,0].detach().sigmoid()
        mask=(overlap>=.30)&(target>=.25)&(target>student_probability+.05)
        mask[first_scale:]=False
        anchors=torch.where(mask)[0]
        if not len(anchors):continue
        strength=target[anchors]*overlap[anchors]
        anchors=anchors[strength.topk(min(8,len(anchors))).indices]
        t=target[anchors].clamp(1e-5,1-1e-5)
        bce=F.binary_cross_entropy_with_logits(logits[batch_index,0,anchors],t,reduction='none')
        entropy=-(t*t.log()+(1-t)*torch.log1p(-t))
        terms.append((bce-entropy).mean());count+=len(anchors)
    if not terms:return base,items
    kd=torch.stack(terms).mean();assert torch.isfinite(kd)
    assert base.ndim==1 and len(base)==3,'Do not broadcast KD into all loss components'
    total=base.clone();total[1]=total[1]+2.0*kd*batch['img'].shape[0]
    report=dict(items);key=next(k for k in report if 'cls' in k)
    report[key]=report[key]+2.0*kd.detach()
    LAST=dict(eligible_images=len(eligible),anchors=count,kl=float(kd.detach()))
    CALLS+=1
    if CALLS%50==1:
        with LOG.open('a',encoding='utf-8') as f:f.write(json.dumps(dict(call=CALLS,**LAST))+'\n')
    return total,report

def install_teacher(path,log):
    global TEACHER,LOG
    LOG=Path(log)
    TEACHER=YOLO(str(path)).model.float().cuda().eval()
    for p in TEACHER.parameters():p.requires_grad_(False)
    assert TEACHER.model[-1].end2end is False
    DetectionModel.loss=wrapped_loss

def preflight(root):
    """Check finite KD and gradients on training images only, then discard probe."""
    import cv2,numpy as np
    from types import SimpleNamespace
    from ultralytics.data.augment import LetterBox
    from ultralytics.cfg import DEFAULT_CFG_DICT
    root=Path(root);rows=json.loads((root/'dataset/index.json').read_text(encoding='utf-8'))
    rows=[r for r in rows if r['split']=='train' and r['bbox'] and r['area']<.0003]
    probe=YOLO(str(root/'initial.pt')).model.float().cuda().train()
    saved_args=probe.args if isinstance(probe.args,dict) else vars(probe.args)
    probe.args=SimpleNamespace(**{**DEFAULT_CFG_DICT,**saved_args})
    for p in probe.parameters():p.requires_grad_(True)
    checked=[]
    for r in rows[:20]:
        image=cv2.imdecode(np.fromfile(r['image'],dtype=np.uint8),cv2.IMREAD_COLOR)
        height,width=image.shape[:2];ratio=min(640/height,640/width)
        dh=(640-round(height*ratio))/2;dw=(640-round(width*ratio))/2
        padded=LetterBox(new_shape=(640,640),auto=False)(image=image)
        img=torch.from_numpy(np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1))).float().cuda().unsqueeze(0)/255
        b=r['bbox'];target=[((b[0]+b[2])/2*ratio+dw)/640,((b[1]+b[3])/2*ratio+dh)/640,(b[2]-b[0])*ratio/640,(b[3]-b[1])*ratio/640]
        batch=dict(img=img,bboxes=torch.tensor([target],device='cuda'),batch_idx=torch.tensor([0],device='cuda'),cls=torch.zeros((1,1),device='cuda'))
        probe.zero_grad(set_to_none=True);loss,items=probe.loss(batch);assert torch.isfinite(loss).all()
        loss.sum().backward()
        assert any(p.grad is not None and torch.isfinite(p.grad).all() and p.grad.abs().sum()>0 for p in probe.parameters())
        assert all(p.grad is None for p in TEACHER.parameters())
        checked.append(dict(name=r['name'],**LAST))
        if LAST['anchors']>0:break
    assert any(r['anchors']>0 for r in checked),'No valid teacher anchors: do not run useless distillation'
    (root/'loss-preflight.json').write_text(json.dumps(dict(training_only=True,finite_student_gradient=True,teacher_has_no_gradient=True,checks=checked),indent=2),encoding='utf-8')
    del probe;torch.cuda.empty_cache()
