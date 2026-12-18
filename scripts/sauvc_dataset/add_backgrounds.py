#!/usr/bin/env python3
"""Add target-free pool crops as negatives, keeping their source layout partition."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np

REPO=Path(__file__).resolve().parents[2]


def main():
    p=argparse.ArgumentParser();p.add_argument('--dataset',type=Path,default=REPO/'datasets/sauvc_segment_v1')
    args=p.parse_args();root=args.dataset.resolve();rng=np.random.default_rng(20261023);report={}
    for split in ['train','val','test']:
        images=sorted(p for p in (root/'images'/split).glob('*.jpg') if '_bg_' not in p.stem)
        goal=len(images)//10;accepted=0;attempt=0
        while accepted<goal and attempt<goal*100:
            path=images[int(rng.integers(len(images)))];attempt+=1
            layout=int(path.stem[1:3]);info=json.loads((root/'scenes'/f'layout_{layout:02d}'/'instances.json').read_text())
            mask=cv2.imread(str(root/'masks'/split/(path.stem+'.png')),cv2.IMREAD_UNCHANGED)
            rgb=cv2.imread(str(path));x=int(rng.integers(0,321));y=int(rng.integers(120,241))
            patch_mask=mask[y:y+240,x:x+320];patch=rgb[y:y+240,x:x+320]
            if np.isin(patch_mask,[i['render_id'] for i in info['instances']]).any():continue
            if patch.mean()<25 or patch.std()<5:continue
            name=f'l{layout:02d}_bg_{accepted:05d}'
            cv2.imwrite(str(root/'images'/split/(name+'.jpg')),cv2.resize(patch,(640,480)),[cv2.IMWRITE_JPEG_QUALITY,94])
            cv2.imwrite(str(root/'masks'/split/(name+'.png')),cv2.resize(patch_mask,(640,480),interpolation=cv2.INTER_NEAREST))
            (root/'labels'/split/(name+'.txt')).write_text('')
            (root/'metadata'/split/(name+'.json')).write_text(json.dumps({'layout':layout,'source':path.name,'crop_xywh':[x,y,320,240],'target_free_verified_by_raw_instance_ids':True})+'\n')
            accepted+=1
        if accepted<goal:raise RuntimeError('Unable to find enough genuine target-free crops')
        report[split]={'negative_crops':accepted,'attempts':attempt}
    (root/'background_report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))

if __name__=='__main__':main()
