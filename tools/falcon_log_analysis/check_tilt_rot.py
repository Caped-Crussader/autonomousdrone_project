"""(1) Are Pose6Dof attitudes with boresight tilt>60deg real? (2) Split PnP-vs-Pose6Dof rotation gap into constant offset + scatter; test latency."""
import sys, numpy as np, pandas as pd
sys.path.insert(0, sys.argv[2])
from pnp_common import *
from scipy.spatial.transform import Rotation as Rot
rc = pd.read_csv(sys.argv[1]+'/rel_cb.csv'); rc = rc[(rc.beacon_id>0)&(rc.p_valid==1)]
pc = pd.read_csv(sys.argv[1]+'/pose_cb.csv')
pc['key']=list(zip(pc.x.round(6),pc.y.round(6),pc.z.round(6))); row=dict(zip(pc.key, range(len(pc))))
rc = rc.assign(key=list(zip(rc.px.round(6),rc.py.round(6),rc.pz.round(6)))); rc['prow']=rc.key.map(row)
PR = Rot.from_quat(pc[['qx','qy','qz','qw']].values); PX = pc[['x','y','z']].values
tilt_all = np.degrees(np.arccos(np.clip(PR.as_matrix()[:,1,1],-1,1)))
recs=[]; x0=None; last=None
for k,(n,g) in enumerate(rc.groupby('n')):
    pr = int(g.prow.iloc[0]); tl = tilt_all[pr]
    if not (k%4==0 or tl>60): continue
    gm = g[g.beacon_id.isin(MAPPED)]
    if len(gm)<5: continue
    B=np.array([MAP[b] for b in gm.beacon_id])
    res = solve(B, gm.x_angle.values, gm.z_angle.values,'tan', x0 if (last is not None and n-last<20) else None)
    if res is None or res[1]>3e-3: continue
    x0=res[0]; last=n
    recs.append((n, pr, tl, len(gm), *x0))
a = np.array(recs); n_,pr,tl,nb = a[:,0],a[:,1].astype(int),a[:,2],a[:,3]
Rp = Rot.from_rotvec(a[:,4:7]); tp=a[:,7:10]
Rs = PR[pr]; dR = (Rs.inv()*Rp); dang=np.degrees(dR.magnitude()); dpos=np.linalg.norm(tp-PX[pr],axis=1)*1e3
hi = tl>60
print(f"compared {len(a)} frames; tilt>60: {hi.sum()}  (pose rows with tilt>60 in total: {(tilt_all>60).sum()}, row range {np.where(tilt_all>60)[0].min()+1}-{np.where(tilt_all>60)[0].max()+1})")
tp_tilt = np.degrees(np.arccos(np.clip(Rp.as_matrix()[:,1,1],-1,1)))
for nm,m in (("tilt<=60",~hi),("tilt>60",hi)):
    if m.sum(): print(f"  {nm}: |dR| median {np.median(dang[m]):.2f} p95 {np.percentile(dang[m],95):.2f} max {dang[m].max():.1f} deg; |dpos| median {np.median(dpos[m]):.1f} p95 {np.percentile(dpos[m],95):.1f} mm; PnP tilt range {tp_tilt[m].min():.1f}-{tp_tilt[m].max():.1f}")
# (2) constant offset vs scatter (use well-tracked frames)
good = pc[['var_x','var_y','var_z']].values[pr].max(1) < 0.05**2
mrv = Rot.from_rotvec(dR[good].as_rotvec()).mean()
print("mean offset rotation Rs^-1*Rp: rotvec deg", np.degrees(mrv.as_rotvec()).round(3), "|.|", np.degrees(mrv.magnitude()).round(3))
sc = np.degrees((mrv.inv()*dR[good]).magnitude()); print("scatter about mean offset: median %.3f p95 %.3f deg" % (np.median(sc), np.percentile(sc,95)))
# latency test: pair PnP with pose rows shifted by L
for L in (-3,-2,-1,0,1,2,3):
    rr = np.clip(pr+L,0,len(pc)-1)
    d = np.degrees((PR[rr].inv()*Rp)[good].magnitude()); dp=np.linalg.norm(tp[good]-PX[rr][good],axis=1)*1e3
    sc2 = np.degrees((Rot.from_rotvec((PR[rr].inv()*Rp)[good].as_rotvec()).mean().inv()*(PR[rr].inv()*Rp)[good]).magnitude())
    print(f"  shift {L:+d}: |dR| median {np.median(d):.3f}  scatter med {np.median(sc2):.3f} deg   |dpos| median {np.median(dp):.1f} mm")
# re-run mapped-beacon recovery from Pose6Dof with the constant rotation offset applied
print("mapped-beacon recovery from Pose6Dof, raw vs offset-corrected (R_corr = Rs*mean_offset):")
for b in MAPPED+[1668]:
    g = rc[(rc.beacon_id==b)]; prr=g.prow.values.astype(int); ok = pc[['var_x','var_y','var_z']].values[prr].max(1)<0.05**2
    dS = ray_from_angles(g.x_angle.values[ok], g.z_angle.values[ok],'tan'); C=PX[prr[ok]]
    p0,perp0,_,_ = tri(C, PR[prr[ok]].apply(dS)); p1,perp1,_,_ = tri(C, (PR[prr[ok]]*mrv).apply(dS))
    t = np.array(MAP[b]) if b in MAP else None
    e = lambda p: "" if t is None else f"|err| {np.linalg.norm(p-t)*1e3:5.1f} mm"
    print(f"  {b}: raw {p0.round(4)} {e(p0)} perp-med {np.median(perp0)*1e3:.1f} | corrected {p1.round(4)} {e(p1)} perp-med {np.median(perp1)*1e3:.1f}; rays>10cm: {(perp0>0.1).sum()}")
