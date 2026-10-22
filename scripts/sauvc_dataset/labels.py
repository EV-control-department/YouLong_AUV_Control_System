"""Mask-to-polygon conversion preserving holes with narrow contour bridges."""
import cv2
import numpy as np
from ultralytics.data.converter import merge_multi_segment


def polygons(mask, instances, minimum_pixels=16):
    labels, annotations = [], []
    h,w=mask.shape
    for inst in instances:
        visible=(mask==inst['render_id']).astype(np.uint8)
        count=int(visible.sum())
        if count<minimum_pixels:
            continue
        contours,_=cv2.findContours(visible,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
        segments=[]
        for contour in contours:
            contour=cv2.approxPolyDP(contour,.35,True).reshape(-1,2).astype(float)
            if len(contour)<2:
                continue
            if len(contour)==2:
                # Keep one-pixel-wide rods instead of retaining only their foot.
                direction=contour[1]-contour[0]
                normal=np.array([-direction[1],direction[0]])
                normal=normal/max(np.linalg.norm(normal),1)*.24
                contour=np.array([contour[0]-normal,contour[1]-normal,
                                  contour[1]+normal,contour[0]+normal])
            if len(contour)>=3:
                segments.append(contour)
        if not segments:
            continue
        polygon=np.concatenate(merge_multi_segment(segments),axis=0) if len(segments)>1 else segments[0]
        polygon=polygon.astype(float)/[w,h]
        polygon=np.clip(polygon,0,1)
        labels.append(str(inst['class_id'])+' '+' '.join(f'{p:.6f}' for p in polygon.ravel()))
        ys,xs=np.nonzero(visible)
        annotations.append({'name':inst['name'],'class_id':inst['class_id'],'render_id':inst['render_id'],
                            'visible_pixels':count,'bbox':[int(xs.min()),int(ys.min()),int(xs.max()+1),int(ys.max()+1)]})
    return labels,annotations

