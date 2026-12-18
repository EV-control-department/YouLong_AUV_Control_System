from pathlib import Path
import importlib.util
import cv2
import numpy as np

spec=importlib.util.spec_from_file_location('labels',Path(__file__).with_name('labels.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def test_hole_and_separate_visible_pieces_keep_one_instance():
    mask=np.zeros((200,240),np.uint16)
    cv2.rectangle(mask,(30,30),(170,170),30,-1)
    cv2.rectangle(mask,(40,40),(160,160),0,-1)
    cv2.rectangle(mask,(200,50),(220,100),30,-1)
    rows,annotations=module.polygons(mask,[{'render_id':30,'class_id':3,'name':'gate_red_stick'}])
    assert len(rows)==len(annotations)==1
    poly=np.array(rows[0].split()[1:],float).reshape(-1,2)*[240,200]
    reconstructed=np.zeros(mask.shape,np.uint8)
    cv2.fillPoly(reconstructed,[np.rint(poly).astype(np.int32)],1)
    truth=mask==30
    assert np.logical_and(truth,reconstructed).sum()/np.logical_or(truth,reconstructed).sum()>.95
    assert reconstructed[100,100]==0


def test_thin_rod_is_not_replaced_by_only_its_foot():
    mask=np.zeros((200,240),np.uint16)
    cv2.line(mask,(100,20),(100,150),30,1)
    cv2.rectangle(mask,(98,148),(102,152),30,-1)
    rows,_=module.polygons(mask,[{'render_id':30,'class_id':5,'name':'flare_red'}])
    assert len(rows)==1
    poly=np.array(rows[0].split()[1:],float).reshape(-1,2)*[240,200]
    reconstructed=np.zeros(mask.shape,np.uint8)
    cv2.fillPoly(reconstructed,[np.rint(poly).astype(np.int32)],1)
    assert reconstructed[30:140,100].all()
