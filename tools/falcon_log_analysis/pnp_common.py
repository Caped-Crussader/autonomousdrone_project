import numpy as np, pandas as pd
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
Q = 19660/65536.0
MAP = {1665:(-Q,0,Q),1678:(-Q,0,0),1672:(-Q,0,-Q),1664:(Q,0,Q),1671:(Q,0,0),1677:(Q,0,-Q)}
MAPPED = sorted(MAP)

def angles_from_vec(v, model):
    x,y,z = v[...,0], v[...,1], v[...,2]
    if model == 'tan':   # xa=atan(x/y), za=atan(z/y)
        return np.arctan2(x,y), np.arctan2(z,y)
    if model == 'azel':  # xa azimuth in x-y plane, za elevation
        return np.arctan2(x,y), np.arctan2(z,np.hypot(x,y))
    if model == 'elaz':  # za in z-y plane, xa elevation out of it
        return np.arctan2(x,np.hypot(y,z)), np.arctan2(z,y)
    raise ValueError

def ray_from_angles(xa, za, model):
    if model == 'tan':
        v = np.stack([np.tan(xa), np.ones_like(xa), np.tan(za)], -1)
    elif model == 'azel':
        v = np.stack([np.sin(xa)*np.cos(za), np.cos(xa)*np.cos(za), np.sin(za)], -1)
    elif model == 'elaz':
        v = np.stack([np.sin(xa), np.cos(xa)*np.cos(za), np.cos(xa)*np.sin(za)], -1)
    return v/np.linalg.norm(v, axis=-1, keepdims=True)

def resid(params, B, xa, za, model):
    R = Rot.from_rotvec(params[:3]).as_matrix(); t = params[3:]
    v = (B - t) @ R          # = R^T (b - t) per row
    px, pz = angles_from_vec(v, model)
    r = np.concatenate([np.angle(np.exp(1j*(px-xa))), np.angle(np.exp(1j*(pz-za)))])
    # penalise beacons behind sensor
    return r + 10*np.concatenate([np.maximum(0,-v[:,1]), np.zeros(len(v))])

INITS = [np.r_[Rot.from_euler('y',a,degrees=True).as_rotvec(), 0,-1,0] for a in (180,0,90,-90)] + \
        [np.r_[(Rot.from_euler('y',a,degrees=True)*Rot.from_euler('x',b,degrees=True)).as_rotvec(), 0,-1,0] for a in (180,0) for b in (30,-30)]

def solve(B, xa, za, model, x0=None):
    best=None
    cands = ([x0] if x0 is not None else []) + INITS
    for i,c in enumerate(cands):
        s = least_squares(resid, c, args=(B,xa,za,model), method='lm' if len(B)*2>=6 else 'trf')
        rms = np.sqrt(np.mean(s.fun**2))
        if s.x[4] < 0 and (best is None or rms < best[1]):
            best = (s.x, rms)
        if i==0 and x0 is not None and best is not None and best[1] < 3e-3:
            break
    return best

def load_rel(path):
    r = pd.read_csv(path)
    frames = {}
    for fi, g in r.groupby('frame_idx'):
        frames[fi] = {int(b):(xa,za,I,W) for b,xa,za,I,W in zip(g.beacon_id,g.x_angle_rad,g.z_angle_rad,g.intensity,g.width)}
    return r, frames

def tri(C, D):
    """least-squares intersection of rays (centres C, unit dirs D)"""
    A = np.zeros((3,3)); b = np.zeros(3)
    for c,d in zip(C,D):
        P = np.eye(3)-np.outer(d,d); A += P; b += P@c
    p = np.linalg.solve(A,b)
    # perpendicular distances
    diff = p - C
    perp = diff - (np.sum(diff*D,1))[:,None]*D
    return p, np.linalg.norm(perp,axis=1), np.linalg.cond(A), np.linalg.eigvalsh(A)
