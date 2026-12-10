"""YOLO11 object detection on the G1 RGB camera (ONNX Runtime, background thread).

Output only: class name, confidence, pixel bounding box and timestamps. This
module never issues velocity commands and is not read by navigation,
locomotion or the safety supervisor. Detections come from the RGB image
alone; USD semantic labels are never used.

`YoloOnnx` is pure numpy + onnxruntime (used by the MuJoCo camera); `YoloWorker` runs it off the
physics thread.
"""
from pathlib import Path
import json,threading,time
import numpy as np
from perception.yolo_config import verify_model,ROOT

PALETTE=[(255,56,56),(72,249,10),(0,194,255),(255,178,29),(207,210,49),(146,204,23),(61,219,134),(26,147,52),(0,212,187),(255,149,200),(132,56,255),(82,0,133)]


def resize(image,width,height):
    try:
        import cv2
        return cv2.resize(image,(width,height),interpolation=cv2.INTER_LINEAR)
    except ImportError:
        from PIL import Image
        return np.asarray(Image.fromarray(image).resize((width,height),Image.BILINEAR))


def nms(boxes,scores,threshold):
    order=scores.argsort()[::-1]; keep=[]
    area=(boxes[:,2]-boxes[:,0])*(boxes[:,3]-boxes[:,1])
    while order.size:
        i=order[0]; keep.append(i)
        rest=order[1:]
        width=np.clip(np.minimum(boxes[i,2],boxes[rest,2])-np.maximum(boxes[i,0],boxes[rest,0]),0,None)
        height=np.clip(np.minimum(boxes[i,3],boxes[rest,3])-np.maximum(boxes[i,1],boxes[rest,1]),0,None)
        overlap=width*height
        order=rest[overlap/(area[i]+area[rest]-overlap+1e-9)<=threshold]
    return keep


def preload_cuda_runtime():
    """Make the CUDA 12 / cuDNN 9 libraries from the nvidia-* pip packages visible to ONNX Runtime.

    Isaac Sim ships them in `isaacsim.pip.nv` but not on the loader path, so the
    CUDA provider cannot find libcudnn.so.9 by itself. Loading them by full path
    changes nothing on disk and nothing in Isaac Sim's own packages.
    """
    import ctypes,sys
    loaded=[]
    for base in sys.path:
        root=Path(base)/'nvidia'
        if not (root/'cudnn/lib').is_dir(): continue
        for package in ['cuda_runtime','nvjitlink','cublas','cufft','curand','cusparse','cusolver','cuda_nvrtc','cudnn']:
            for library in sorted((root/package/'lib').glob('*.so*')):
                try: ctypes.CDLL(str(library),mode=ctypes.RTLD_GLOBAL); loaded.append(library.name)
                except OSError: pass
        break
    return loaded


class YoloOnnx:
    def __init__(self,config):
        import onnxruntime as ort
        self.config=config; self.imgsz=config['imgsz']
        self.names=json.loads((ROOT/config['class_names']).read_text())
        self.names={int(k):v for k,v in self.names.items()}
        model=verify_model(config)
        providers=['CPUExecutionProvider']
        if config['provider']=='cuda':
            preload_cuda_runtime()
            providers=[('CUDAExecutionProvider',{'device_id':int(config['cuda_device_id'])}),'CPUExecutionProvider']
        options=ort.SessionOptions(); options.intra_op_num_threads=2; options.inter_op_num_threads=1; options.log_severity_level=3
        self.session=ort.InferenceSession(str(model),sess_options=options,providers=providers)
        self.provider=self.session.get_providers()[0]
        entry=self.session.get_inputs()[0]; self.input_name=entry.name
        shape=entry.shape; fixed=[d for d in shape[2:] if isinstance(d,int)]
        if fixed and fixed!=[self.imgsz,self.imgsz]: raise ValueError(f'Model input {shape} does not match imgsz {self.imgsz}')
        output=self.session.get_outputs()[0].shape
        if output[1]!=4+len(self.names): raise ValueError(f'Unexpected YOLO output shape {output}')
        wanted=config.get('classes'); self.class_filter=None
        if wanted:
            index={v:k for k,v in self.names.items()}
            self.class_filter=np.array([index[name] for name in wanted])
        for _ in range(3): self.session.run(None,{self.input_name:np.zeros((1,3,self.imgsz,self.imgsz),dtype=np.float32)})

    def preprocess(self,rgb):
        """Letterbox to imgsz x imgsz (grey 114 padding), RGB, 0-1, NCHW."""
        height,width=rgb.shape[:2]; gain=min(self.imgsz/height,self.imgsz/width)
        new_w,new_h=round(width*gain),round(height*gain)
        pad_w,pad_h=(self.imgsz-new_w)/2,(self.imgsz-new_h)/2
        left,top=round(pad_w-.1),round(pad_h-.1)
        canvas=np.full((self.imgsz,self.imgsz,3),114,dtype=np.uint8)
        canvas[top:top+new_h,left:left+new_w]=resize(rgb,new_w,new_h) if (new_w,new_h)!=(width,height) else rgb
        tensor=np.ascontiguousarray(canvas.transpose(2,0,1)[None].astype(np.float32)/255.)
        return tensor,(gain,left,top)

    def postprocess(self,output,transform,shape):
        gain,left,top=transform; height,width=shape[:2]
        prediction=output[0].T  # (anchors, 4 + classes)
        scores=prediction[:,4:]
        if self.class_filter is not None:
            masked=np.zeros_like(scores); masked[:,self.class_filter]=scores[:,self.class_filter]; scores=masked
        classes=scores.argmax(1); confidence=scores[np.arange(len(scores)),classes]
        keep=confidence>self.config['confidence_threshold']
        if not keep.any(): return []
        xywh=prediction[keep,:4]; classes=classes[keep]; confidence=confidence[keep]
        boxes=np.stack([xywh[:,0]-xywh[:,2]/2,xywh[:,1]-xywh[:,3]/2,xywh[:,0]+xywh[:,2]/2,xywh[:,1]+xywh[:,3]/2],axis=1)
        # Class-aware NMS: shift each class into its own coordinate range.
        selected=nms(boxes+classes[:,None]*4096.,confidence,self.config['iou_threshold'])[:self.config['max_detections']]
        boxes=boxes[selected]; boxes[:,[0,2]]=(boxes[:,[0,2]]-left)/gain; boxes[:,[1,3]]=(boxes[:,[1,3]]-top)/gain
        boxes[:,[0,2]]=boxes[:,[0,2]].clip(0,width); boxes[:,[1,3]]=boxes[:,[1,3]].clip(0,height)
        return [{'class_id':int(c),'class_name':self.names[int(c)],'confidence':float(p),'bbox_xyxy':[float(v) for v in b]}
                for c,p,b in zip(classes[selected],confidence[selected],boxes)]

    def detect(self,rgb):
        """rgb: HxWx3 uint8. Returns (detections, timing in ms)."""
        t0=time.perf_counter(); tensor,transform=self.preprocess(rgb)
        t1=time.perf_counter(); output=self.session.run(None,{self.input_name:tensor})[0]
        t2=time.perf_counter(); detections=self.postprocess(output,transform,rgb.shape)
        t3=time.perf_counter()
        return detections,{'preprocess_ms':(t1-t0)*1000,'inference_ms':(t2-t1)*1000,'postprocess_ms':(t3-t2)*1000,'total_ms':(t3-t0)*1000}


def annotate(rgb,detections,footer=None):
    """Draw boxes, class names and confidences. Returns a new uint8 image."""
    from PIL import Image,ImageDraw
    image=Image.fromarray(rgb); draw=ImageDraw.Draw(image)
    for d in detections:
        colour=PALETTE[d['class_id']%len(PALETTE)]; x0,y0,x1,y1=d['bbox_xyxy']
        draw.rectangle([x0,y0,x1,y1],outline=colour,width=2)
        label=f"{d['class_name']} {d['confidence']:.2f}"
        if d.get('distance_m') is not None: label+=f" {d['distance_m']:.2f}m"
        box=draw.textbbox((0,0),label); w,h=box[2]-box[0]+4,box[3]-box[1]+4; y=y0-h if y0>=h else y0
        draw.rectangle([x0,y,x0+w,y+h],fill=colour); draw.text((x0+2,y+1),label,fill=(255,255,255))
    if footer:
        box=draw.textbbox((0,0),footer); draw.rectangle([0,image.height-box[3]-6,box[2]+6,image.height],fill=(0,0,0))
        draw.text((3,image.height-box[3]-3),footer,fill=(255,255,255))
    return np.asarray(image)


class YoloWorker:
    """Runs detection off the simulation thread. Keeps only the newest pending frame."""
    def __init__(self,detector,target_hz):
        self.detector=detector; self.period=1./target_hz
        self.lock=threading.Lock(); self.wake=threading.Event(); self.running=True
        self.pending=None; self.result=None; self.error=None
        self.post=None  # optional callable(payload, detections) -> dict merged into the result, run on this thread
        self.submitted=0; self.processed=0; self.dropped=0; self.history=[]
        self.thread=threading.Thread(target=self._loop,name='yolo-inference',daemon=True); self.thread.start()

    def submit(self,rgb,stamp,payload=None):
        """Constant time: store a reference and return. Never waits for inference."""
        with self.lock:
            if self.pending is not None: self.dropped+=1
            self.pending=(rgb,stamp,time.perf_counter(),payload); self.submitted+=1
        self.wake.set()

    def latest(self):
        with self.lock: return self.result

    def _loop(self):
        last=0.
        while self.running:
            if not self.wake.wait(.2): continue
            wait=self.period-(time.perf_counter()-last)
            if wait>0: time.sleep(wait)
            with self.lock:
                job=self.pending; self.pending=None; self.wake.clear()
            if job is None: continue
            rgb,stamp,submitted,payload=job; last=time.perf_counter(); extra={}
            try:
                detections,timing=self.detector.detect(rgb)
                if self.post is not None and payload is not None:
                    extra=self.post(payload,detections); timing['localization_ms']=extra.get('localization_ms',0.)
            except Exception as error:  # reported by the owner on the main thread
                self.error=repr(error); self.running=False; return
            done=time.perf_counter()
            timing['queue_ms']=(last-submitted)*1000; timing['submit_to_result_ms']=(done-submitted)*1000
            result={**stamp,**extra,'result_index':self.processed+1,'wall_time_result':time.time(),'detections':detections,'timing':timing,'rgb':rgb}
            with self.lock:
                self.result=result; self.processed+=1; self.history.append((done,timing['inference_ms'],timing['submit_to_result_ms']))
                del self.history[:-200]

    def stats(self):
        with self.lock: history=list(self.history); counts=(self.submitted,self.processed,self.dropped)
        if len(history)<2: return {'submitted':counts[0],'processed':counts[1],'dropped':counts[2]}
        span=history[-1][0]-history[0][0]
        return {'submitted':counts[0],'processed':counts[1],'dropped':counts[2],'inference_hz':(len(history)-1)/span if span>0 else 0.,
                'inference_ms_mean':float(np.mean([h[1] for h in history])),'inference_ms_p95':float(np.percentile([h[1] for h in history],95)),
                'submit_to_result_ms_mean':float(np.mean([h[2] for h in history])),'submit_to_result_ms_p95':float(np.percentile([h[2] for h in history],95))}

    def stop(self):
        self.running=False; self.wake.set(); self.thread.join(timeout=5)
