import sys, numpy as np, pickle
sys.path.insert(0, sys.argv[1])
from pnp_common import *
out = pickle.load(open(sys.argv[1]+'/pnp_results.pkl','rb'))
rms = np.array([o['rms'] for o in out]); n=np.array([o['n'] for o in out])
P = np.array([o['p'][3:] for o in out]); fi=np.array([o['fi'] for o in out])
print("solved frames", len(out), "rms mrad pct 50/90/99", np.percentile(rms,[50,90,99])*1e3, "n6", (n==6).sum(), "n5", (n==5).sum())
good = rms < 3e-3
print("good (rms<3mrad)", good.sum())
print("sensor pos (PnP) min", P[good].min(0).round(3), "max", P[good].max(0).round(3), "std", P[good].std(0).round(3))
dist = np.linalg.norm(P,axis=1); print("dist to origin min/med/max", dist[good].min().round(3), np.median(dist[good]).round(3), dist[good].max().round(3))
C = P[good]; D = np.array([o['d1668'] for o in out])[good]
p, perp, cond, eig = tri(C,D)
print("\n1668 triangulated (map, m):", p.round(4), " perp-dist med/p90 (mm)", np.median(perp)*1e3, np.percentile(perp,90)*1e3, "cond", cond, "eig", eig.round(1))
# robust re-fit: drop >3*median perp
keep = perp < 5*np.median(perp)
p2, perp2, cond2, _ = tri(C[keep], D[keep]); print("1668 robust refit:", p2.round(4), "kept", keep.sum())
# block bootstrap over time (blocks of 100 consecutive solved frames)
rng=np.random.default_rng(1); nb = len(C)//100; ests=[]
for _ in range(300):
    idx = np.concatenate([np.arange(b*100,(b+1)*100) for b in rng.integers(0,nb,nb)])
    ests.append(tri(C[idx],D[idx])[0])
ests=np.array(ests); print("block-bootstrap std (mm)", (ests.std(0)*1e3).round(2))
# conditioning: angles between 1668 rays
cosmat = D @ D.mean(0)/np.linalg.norm(D.mean(0))
ang = np.degrees(np.arccos(np.clip(cosmat,-1,1))); print("1668 ray spread: deviation from mean dir, max", ang.max().round(2), "deg; p95", np.percentile(ang,95).round(2))
# pairwise max angle approx via extreme rays
i=np.argmax(ang); maxpair = np.degrees(np.arccos(np.clip(D@D[i],-1,1))).max(); print("max pairwise ray angle ~", maxpair.round(1), "deg")
# split halves (time) consistency
h = len(C)//2
print("first half", tri(C[:h],D[:h])[0].round(4), "second half", tri(C[h:],D[h:])[0].round(4))
# claimed position check: angular error of rays to claimed (0,0,0.3)
for name,pt in (("claimed (0,0,0.3)",np.array([0,0,Q])), ("estimate",p)):
    v = pt - C; v/=np.linalg.norm(v,axis=1)[:,None]; e=np.degrees(np.arccos(np.clip(np.sum(v*D,1),-1,1)))
    print(f"angular miss of 1668 rays vs {name}: median {np.median(e):.2f} deg, p90 {np.percentile(e,90):.2f}")
# LOO validation
print("\nLeave-one-out recovery of mapped beacons (same code path):")
for tb in [1664,1677,1665,1672,1671,1678]:
    Cs=[];Ds=[]
    for o in out:
        if 'loo' in o and tb in o['loo'] and o['loo'][tb][2]<3e-3:
            Cs.append(o['loo'][tb][0]); Ds.append(o['loo'][tb][1])
    Cs=np.array(Cs);Ds=np.array(Ds); pe, pp, cd, _ = tri(Cs,Ds)
    print(f"  {tb}: true {np.round(MAP[tb],3)}  est {pe.round(4)}  err {(pe-np.array(MAP[tb]))*1e3} mm  |err| {np.linalg.norm(pe-np.array(MAP[tb]))*1e3:.1f} mm  nrays {len(Cs)}  perp med {np.median(pp)*1e3:.1f} mm")
np.save(sys.argv[1]+'/pnp_positions.npy', np.c_[fi, P, rms])
