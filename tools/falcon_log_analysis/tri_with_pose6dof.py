"""Triangulate beacons using SDK Pose6Dof snapshots taken inside the RelativeAngle callback (replay/out/rel_cb.csv)."""
import sys, numpy as np, pandas as pd
sys.path.insert(0, sys.argv[2])
from pnp_common import MAP, Q, ray_from_angles, tri
from scipy.spatial.transform import Rotation as Rot
rc = pd.read_csv(sys.argv[1]+'/rel_cb.csv')
rc = rc[(rc.beacon_id>0) & (rc.p_valid==1)].copy()
pc = pd.read_csv(sys.argv[1]+'/pose_cb.csv')
# quality gate: snapshot pose with small variance -> join via exact pose values to pose_cb row to get variance
pc['key'] = list(zip(pc.x.round(6), pc.y.round(6), pc.z.round(6)))
sig = dict(zip(pc.key, np.sqrt(pc[['var_x','var_y','var_z']].values).max(1)))
rc['key'] = list(zip(rc.px.round(6), rc.py.round(6), rc.pz.round(6)))
rc['psig'] = rc.key.map(sig)
print("rows", len(rc), "snapshot matched to a pose_cb row:", rc.psig.notna().mean().round(4))
rc = rc[rc.psig < 0.05]
def run(conv, beacon, sub=1):
    g = rc[rc.beacon_id==beacon].iloc[::sub]
    R = Rot.from_quat(g[['qx','qy','qz','qw']].values)
    if conv=='T_MS': pass
    elif conv=='inverse': R = R.inv()
    dS = ray_from_angles(g.x_angle.values, g.z_angle.values, 'tan')
    dM = R.apply(dS)
    C = g[['px','py','pz']].values
    if conv=='inverse':  # pose is map-in-sensor: sensor position = -R^T t
        C = -R.apply(C)
    p, perp, cond, eig = tri(C, dM)
    return p, perp, cond, len(g), C, dM
for conv in ('T_MS','inverse'):
    p,perp,_,n,_,_ = run(conv,1664,5); print(f"[{conv}] 1664 -> {p.round(4)} (true {np.round(MAP[1664],3)}), perp med {np.median(perp)*1e3:.1f} mm")
print("\nUsing Pose6Dof as T_M<-S (sensor pose in map), tan ray model, all frames with sigma<5cm:")
for b in [1664,1677,1665,1672,1671,1678,1668]:
    p,perp,cond,n,C,D = run('T_MS',b)
    truth = np.array(MAP[b]) if b in MAP else None
    err = "" if truth is None else f" err {((p-truth)*1e3).round(1)} mm |err| {np.linalg.norm(p-truth)*1e3:.1f} mm"
    print(f"  {b}: est {p.round(4)}{err}  n={n} perp med/p90 {np.median(perp)*1e3:.1f}/{np.percentile(perp,90)*1e3:.1f} mm  cond {cond:.1f}")
    if b==1668:
        rng=np.random.default_rng(2); nb=len(C)//200; ests=[]
        for _ in range(200):
            idx=np.concatenate([np.arange(k*200,(k+1)*200) for k in rng.integers(0,nb,nb)]); ests.append(tri(C[idx],D[idx])[0])
        print("     1668 block-bootstrap std (mm)", (np.std(ests,0)*1e3).round(2))
        dist = np.linalg.norm(C-p,axis=1); print("     sensor-to-1668 distance min/med/max", dist.min().round(2), np.median(dist).round(2), dist.max().round(2))
        print("     sensor pos spread (std m)", C.std(0).round(3), "range x", C[:,0].min().round(2), C[:,0].max().round(2), "y", C[:,1].min().round(2), C[:,1].max().round(2), "z", C[:,2].min().round(2), C[:,2].max().round(2))
        # angle subtended at 1668 by viewpoints
        u = (C-p)/dist[:,None]; m=u.mean(0); m/=np.linalg.norm(m)
        a = np.degrees(np.arccos(np.clip(u@m,-1,1))); i=np.argmax(a); print("     viewpoint spread seen from 1668: max dev from mean %.1f deg, max pairwise ~%.1f deg" % (a.max(), np.degrees(np.arccos(np.clip(u@u[i],-1,1))).max()))
        # intensity/width vs distance
        g = rc[(rc.beacon_id==1668)]
        for lo,hi in ((0.6,1.2),(1.2,1.8),(1.8,2.4),(2.4,3.0)):
            mk=(dist>=lo)&(dist<hi)
            if mk.sum(): print(f"     d in [{lo},{hi}) n={mk.sum()} median width {np.median(g.width.values[mk]):.2f}  median intensity {np.median(g.intensity.values[mk]):.1f}")
    # bearing residual of measured rays vs the triangulated point
# split by halves of time
g = rc[rc.beacon_id==1668]; h=len(g)//2
for name,gg in (("first half",g.iloc[:h]),("second half",g.iloc[h:])):
    R=Rot.from_quat(gg[['qx','qy','qz','qw']].values); p=tri(gg[['px','py','pz']].values, R.apply(ray_from_angles(gg.x_angle.values,gg.z_angle.values,'tan')))[0]; print("  1668", name, p.round(4))
