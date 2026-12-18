#!/usr/bin/env python3
"""Train/evaluate YOLO11n-seg only after every independent capture has finished."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
import torch
from ultralytics import YOLO
from labels import polygons

REPO=Path(__file__).resolve().parents[2]


def audit(dataset):
    all_hashes={};summary={}
    reports={int(p.parent.name.split('_')[1]):json.loads(p.read_text())
             for p in (dataset/'scenes').glob('layout_*/capture_report.json')}
    if len(reports)<10:raise ValueError('Capture reports incomplete')
    for layout, report in reports.items():
        images=[p for p in (dataset/'images'/report['split']).glob(f'l{layout:02d}_*.jpg') if '_bg_' not in p.stem]
        if len(images)!=report['images']:
            raise ValueError(f'Capture report/image count mismatch: layout {layout}')
        if len(report['geometric_id_checks'])<10:
            raise ValueError(f'Insufficient independent engine ID checks: layout {layout}')
    # Re-export labels from lossless source masks, including cutouts/occluded pieces.
    layout_instances = {int(p.parent.name.split('_')[1]):json.loads(p.read_text())['instances']
                        for p in (dataset/'scenes').glob('layout_*/instances.json')}
    fidelity=[]
    for split in ['train','val','test']:
        for mask_file in sorted((dataset/'masks'/split).glob('*.png')):
            mask=cv2.imread(str(mask_file),cv2.IMREAD_UNCHANGED)
            layout=int(mask_file.stem[1:3])
            rows,annotations=polygons(mask,layout_instances[layout])
            (dataset/'labels'/split/(mask_file.stem+'.txt')).write_text('\n'.join(rows)+('\n' if rows else ''))
            for row,annotation in zip(rows,annotations):
                poly=np.array(row.split()[1:],float).reshape(-1,2)*[mask.shape[1],mask.shape[0]]
                raster=np.zeros(mask.shape,np.uint8)
                cv2.fillPoly(raster,[np.rint(poly).astype(np.int32)],1)
                truth=mask==annotation['render_id']
                fidelity.append(float(np.logical_and(raster,truth).sum()/np.logical_or(raster,truth).sum()))
    (dataset/'polygon_audit.json').write_text(json.dumps({'instances':len(fidelity),
        'median_iou_to_raw_instance_mask':float(np.median(fidelity)),
        'p05_iou':float(np.percentile(fidelity,5)), 'minimum_iou':min(fidelity)},indent=2)+'\n')
    if np.median(fidelity)<.95:raise ValueError('Polygon fidelity failed')
    for split in ['train','val','test']:
        images=sorted((dataset/'images'/split).glob('*.jpg'))
        if not images:raise ValueError('Empty split: '+split)
        counts=Counter();empty=0
        for image in images:
            digest=hashlib.sha256(image.read_bytes()).hexdigest()
            if digest in all_hashes and all_hashes[digest]!=split:
                raise ValueError('Identical images leak across splits')
            all_hashes[digest]=split
            label=dataset/'labels'/split/(image.stem+'.txt')
            rows=label.read_text().splitlines()
            if not rows:empty+=1
            for row in rows:
                parts=row.split();cid=int(parts[0]);xy=np.asarray(parts[1:],float)
                if not 0<=cid<11 or len(xy)<6 or len(xy)%2 or not np.isfinite(xy).all() or np.any(xy<0) or np.any(xy>1):
                    raise ValueError('Invalid segment: '+str(label))
                counts[cid]+=1
        if set(counts)!=set(range(11)):raise ValueError(f'Missing labelled classes in {split}: {set(range(11))-set(counts)}')
        summary[split]={'images':len(images),'instances':dict(counts),'empty_images':empty}
    (dataset/'dataset_audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    return summary


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--dataset',type=Path,default=REPO/'datasets/sauvc_segment_v1')
    p.add_argument('--pretrained',type=Path,default=Path('/home/origin/Datasets20260815WUURC/yolo11n-seg.pt'))
    p.add_argument('--epochs',type=int,default=50)
    p.add_argument('--wait-for-capture',action='store_true')
    args=p.parse_args();dataset=args.dataset.resolve()
    if args.wait_for_capture:
        deadline=time.monotonic()+3600
        while len(list((dataset/'scenes').glob('layout_*/capture_report.json')))<10:
            if time.monotonic()>deadline:raise TimeoutError('Capture did not finish within one hour')
            time.sleep(5)
    report=audit(dataset)
    print('DATASET AUDIT '+json.dumps(report),flush=True)
    if not torch.cuda.is_available():raise RuntimeError('CUDA unavailable; refusing accidental CPU training')
    torch.set_num_threads(6)
    model=YOLO(str(args.pretrained))
    if model.task!='segment':raise ValueError('Expected segmentation pretrained weights')
    model.train(data=str(dataset/'data.yaml'),epochs=args.epochs,imgsz=640,batch=12,device=0,
                workers=4,project=str(dataset/'runs'),name='yolo11n_seg',exist_ok=True,
                seed=20261022,patience=12,optimizer='AdamW',lr0=.002,cos_lr=True,
                hsv_h=.005,hsv_s=.2,hsv_v=.25,degrees=8,translate=.15,scale=.4,
                fliplr=.5,flipud=0,mosaic=.5,close_mosaic=10,mixup=0,amp=True,
                plots=True,cache=False,save_period=10)
    best=dataset/'runs/yolo11n_seg/weights/best.pt'
    model=YOLO(str(best))
    metrics=model.val(data=str(dataset/'data.yaml'),split='test',imgsz=640,batch=12,device=0,
                      project=str(dataset/'runs'),name='test',plots=True)
    results={'weights':str(best),'task':model.task,'names':model.names,
             'test_metrics':{str(k):float(v) for k,v in metrics.results_dict.items()},
             'box_map50_per_class':dict(zip(map(str,metrics.box.ap_class_index),map(float,metrics.box.ap50))),
             'mask_map50_per_class':dict(zip(map(str,metrics.seg.ap_class_index),map(float,metrics.seg.ap50))),
             'speed_ms':metrics.speed,'dataset':report}
    (dataset/'training_report.json').write_text(json.dumps(results,indent=2)+'\n')
    destination=REPO/'workspace_auv/src/datas/SAUVC_yolo11n_seg.pt'
    shutil.copy2(best,destination)
    destination.with_suffix('.json').write_text(json.dumps(results,indent=2)+'\n')
    model.predict(source=str(dataset/'images/test'),imgsz=640,conf=.35,device=0,
                  project=str(dataset/'runs'),name='predictions',save=True,verbose=False)
    print('TRAINING COMPLETE '+json.dumps(results),flush=True)

if __name__=='__main__':main()
