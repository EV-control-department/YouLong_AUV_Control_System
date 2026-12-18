"""Frame-pose stereo triangulation for the local alignment controller (odom)."""
import math
import numpy as np


def rotation(pose):
    r,p,y=map(math.radians,pose[3:6]);cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def triangulate(left,right,left_pose,right_pose,size,*,hfov_deg=87.19,offset_z=.0645):
    width,height=size;fx=width/(2*math.tan(math.radians(hfov_deg)/2))
    rays=[]
    for pixel,pose,side in ((left,left_pose,-.05),(right,right_pose,.05)):
        R=rotation(pose)
        optical=np.array([(pixel[0]-width/2)/fx,(pixel[1]-height/2)/fx,1.])
        direction=R@np.array([-optical[1],optical[0],optical[2]])
        direction/=np.linalg.norm(direction)
        rays.append((np.array(pose[:3])+R@np.array([-.13,side,offset_z]),direction))
    (a,u),(b,v)=rays;matrix=np.column_stack((u,-v))
    if np.linalg.cond(matrix)>1e4:return None
    distances=np.linalg.lstsq(matrix,b-a,rcond=None)[0]
    if not all(0<float(t)<5 for t in distances):return None
    pa,pb=a+distances[0]*u,b+distances[1]*v
    if np.linalg.norm(pa-pb)>.4:return None
    return tuple(float(v) for v in (pa+pb)/2)


def single_eye_target(pixel,pose,size):
    """Original 10 cm directional fallback when only one eye sees the target."""
    width,height=size
    dx=.1 if pixel[1]<height/2 else -.1 if pixel[1]>height/2 else 0.
    dy=.1 if pixel[0]>width/2 else -.1 if pixel[0]<width/2 else 0.
    a=math.radians(pose[5])
    return (pose[0]+math.cos(a)*dx-math.sin(a)*dy,
            pose[1]+math.sin(a)*dx+math.cos(a)*dy,pose[2])
