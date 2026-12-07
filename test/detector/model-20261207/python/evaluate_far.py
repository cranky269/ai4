"""Portable single-model ONNX check of the bundled 30 unmodified source images."""
import argparse,hashlib,json,os
from pathlib import Path
os.environ['YOLO_AUTOINSTALL']='false'
os.environ['YOLO_OFFLINE']='true'
os.environ.setdefault('YOLO_CONFIG_DIR',str(Path(__file__).resolve().parent/'.yolo-config'))
import cv2,numpy as np,onnxruntime as ort
import ultralytics
from ultralytics import YOLO

def iou(a,b):
    inter=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter
    return inter/union if union>0 else 0.

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--model',required=True);parser.add_argument('--data',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();model_path=Path(args.model).resolve(strict=True);data=Path(args.data).resolve(strict=True);output=Path(args.output)
    assert model_path.suffix.lower()=='.onnx','This tool accepts ONNX only, no third-party PT deserialization'
    assert not output.exists(),'Keep previous result: choose a new output filename'
    session=ort.InferenceSession
    def limited(path,sess_options=None,**kw):
        options=sess_options or ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        return session(path,options,**kw)
    ort.InferenceSession=limited;cv2.setNumThreads(1)
    rows=json.loads((data/'index.json').read_text(encoding='utf-8'));assert len(rows)==30
    model=YOLO(str(model_path),task='detect');results=[]
    for r in rows:
        path=data/r['image'];raw=path.read_bytes();assert hashlib.sha256(raw).hexdigest()==r['sha256']
        image=cv2.imdecode(np.frombuffer(raw,dtype=np.uint8),cv2.IMREAD_COLOR);assert image.shape[:2]==(r['height'],r['width'])
        pred=model.predict(image,imgsz=640,conf=.50,iou=.45,max_det=20,device='cpu',verbose=False)[0]
        assert pred.names.get(0)=='drone','Wrong model classes: expected class0=drone'
        boxes=[dict(box=b,confidence=float(c),class_id=int(k),iou=iou(b,r['bbox'])) for b,c,k in zip(pred.boxes.xyxy.tolist(),pred.boxes.conf.tolist(),pred.boxes.cls.tolist())]
        results.append(dict(name=r['name'],correct=any(b['class_id']==0 and b['iou']>=.5 for b in boxes),boxes=boxes))
    result=dict(model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest(),scope='Unmodified historical Gazebo source images; offline locked regression, not new Gazebo or ROS live evidence.',
        settings=dict(conf=.5,imgsz=640,iou=.45,max_det=20,ort_intra=1,ort_inter=1),versions=dict(ultralytics=ultralytics.__version__,onnxruntime=ort.__version__),
        frames=len(results),correct=sum(r['correct'] for r in results),rows=results)
    with output.open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2)
    print(json.dumps({k:result[k] for k in ['model_sha256','frames','correct','settings','versions']}),flush=True)
if __name__=='__main__':main()
