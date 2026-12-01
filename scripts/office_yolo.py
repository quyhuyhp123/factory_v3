"""YOLO inference worker in the existing Ultralytics Python environment."""
import sys
from pathlib import Path
import numpy as np
from ultralytics import YOLO
import json
root=Path(__file__).resolve().parents[1]
model=YOLO(root/'checkpoints/yolo/yolo11n.pt')
for line in sys.stdin:
    frame=Path(line.strip())
    result=model.predict(np.load(frame)[:,:,::-1].copy(),imgsz=320,verbose=False,device='cpu')[0]
    boxes=[{'class':result.names[int(b.cls.item())],'confidence':round(b.conf.item(),3),'xyxy':b.xyxy[0].tolist()} for b in result.boxes]
    target=frame.with_suffix('.json')
    temp=target.with_suffix('.tmp')
    temp.write_text(json.dumps({'frame':frame.name,'detections':boxes}))
    temp.replace(target)
