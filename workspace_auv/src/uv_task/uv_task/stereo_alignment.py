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


def triangulate_front(
    left,
    right,
    left_pose,
    right_pose,
    size=(1280, 960),
    *,
    hfov_deg=57.19,
    offset_x=0.23,
    half_baseline=0.05,
    offset_z=0.076,
    min_distance=0.2,
    max_distance=20.0,
    max_ray_gap=0.8,
    max_cond=1e4,
    max_vertical_diff_px=40.0,
):
    """Front stereo triangulation in odom frame.

    Extrinsics match ``docs/frames/extrinsics_reference.md`` and ``position.py``:
      - ``front_left``  body offset: ``(+offset_x, -half_baseline, +offset_z)``
      - ``front_right`` body offset: ``(+offset_x, +half_baseline, +offset_z)``
      - ``optical_to_body = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]``
        (optical +Z forward → body +X, optical +X right → body +Y,
         optical +Y down → body +Z).
    """
    width, height = size
    if width <= 0 or height <= 0:
        return None
    if max_vertical_diff_px is not None:
        if abs(float(left[1]) - float(right[1])) > float(max_vertical_diff_px):
            return None
    fx = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    rays = []
    for pixel, pose, side in (
        (left, left_pose, -abs(half_baseline)),
        (right, right_pose, abs(half_baseline)),
    ):
        R = rotation(pose)
        optical = np.array([
            (float(pixel[0]) - width / 2.0) / fx,
            (float(pixel[1]) - height / 2.0) / fx,
            1.0,
        ])
        # optical_to_body @ optical = [optical_z, optical_x, optical_y]
        direction = R @ np.array([optical[2], optical[0], optical[1]])
        norm = float(np.linalg.norm(direction))
        if norm <= 1e-9:
            return None
        direction /= norm
        origin = np.array(pose[:3], dtype=float) + R @ np.array([offset_x, side, offset_z])
        rays.append((origin, direction))

    (a, u), (b, v) = rays
    matrix = np.column_stack((u, -v))
    if np.linalg.cond(matrix) > max_cond:
        return None
    distances = np.linalg.lstsq(matrix, b - a, rcond=None)[0]
    if not all(min_distance < float(t) < max_distance for t in distances):
        return None
    pa = a + distances[0] * u
    pb = b + distances[1] * v
    if float(np.linalg.norm(pa - pb)) > max_ray_gap:
        return None
    mid = (pa + pb) / 2.0
    if not np.all(np.isfinite(mid)):
        return None
    return tuple(float(val) for val in mid)


def single_eye_target(pixel,pose,size):
    """Original 10 cm directional fallback when only one eye sees the target."""
    width,height=size
    dx=.1 if pixel[1]<height/2 else -.1 if pixel[1]>height/2 else 0.
    dy=.1 if pixel[0]>width/2 else -.1 if pixel[0]<width/2 else 0.
    a=math.radians(pose[5])
    return (pose[0]+math.cos(a)*dx-math.sin(a)*dy,
            pose[1]+math.sin(a)*dx+math.cos(a)*dy,pose[2])
