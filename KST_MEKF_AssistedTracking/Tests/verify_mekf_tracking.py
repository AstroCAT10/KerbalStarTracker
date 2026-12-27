"""Independent synthetic check of prediction, camera covariance, and association.
Not a C# or KSP runtime test. Requires NumPy and SciPy.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
rng=np.random.default_rng(2026)
A=np.pi/180/3600
f=512/np.tan(np.deg2rad(10))
floor=.8; ns=3.5; maxwin=12
center=np.array([512.5,512.5])
def unit(v):return v/np.linalg.norm(v,axis=-1,keepdims=True)
def project(b):return center+f*b[..., :2]/b[...,2,None]*np.array([1,-1])
def jac(b):
    x,y=b[:2]/b[2]
    return f*np.array([[x*y,-(1+x*x),y],[-(1+y*y),x*y,x]])
# Finite-difference right quaternion error, including nonzero pitch/yaw/roll.
errs=[]
for _ in range(100):
    b=unit(np.r_[rng.uniform(-.19,.19,2),1.])
    j=jac(b);cols=[]
    for e in np.eye(3):
        h=1e-6
        cols.append((project(R.from_rotvec(-h*e).apply(b))-project(R.from_rotvec(h*e).apply(b)))/(2*h))
    errs.append(np.max(np.abs(j-np.array(cols).T)))
assert max(errs)<1e-5
print(f'PASS: right-error image Jacobian, maximum finite-difference discrepancy {max(errs):.3g} px/rad')
# Camera <-> gyro mount and covariance rotation.
mount=R.from_euler('xyz',[23,-41,77],degrees=True)
qgyro=R.from_euler('xyz',[60,20,-10],degrees=True)
qcam=qgyro*mount.inv()
Pgyro=A*A*np.array([[100,15,10],[15,225,25],[10,25,400]])
Pcam=mount.as_matrix()@Pgyro@mount.as_matrix().T
assert np.allclose(np.linalg.eigvalsh(Pgyro),np.linalg.eigvalsh(Pcam),rtol=1e-12,atol=0)
b=unit(np.array([.14,-.12,1.]))
theta=rng.multivariate_normal(np.zeros(3),Pgyro,size=20000)
r=qcam.apply(b)
qgerr=qgyro*R.from_rotvec(theta)
actual=(qgerr*mount.inv()).inv().apply(np.broadcast_to(r,(len(theta),3)).copy())
emp=np.cov((project(actual)-project(b)).T)
theory=jac(b)@Pcam@jac(b).T
relative=np.linalg.norm(emp-theory)/np.linalg.norm(theory)
assert relative<.04
print(f'PASS: rotated covariance and Monte Carlo pixel projection ({relative:.2%} relative covariance error)')
# Two entirely disjoint sky fields, plus dense random background.
fields=[R.identity(),R.from_euler('y',90,degrees=True)]
catalog=np.vstack([q.apply(unit(np.c_[rng.uniform(-.155,.155,(200,2)),np.ones(200)])) for q in fields] +
                  [unit(rng.normal(size=(60000,3)))])
tree=cKDTree(catalog)
chord=2*np.sin(maxwin/f/2)
def solve(obs,prior,P):
    if 3*np.sqrt(np.linalg.eigvalsh(P)[-1])/A>300:return None,0
    edges=[]
    for i,b in enumerate(obs):
        uv=project(b);rows=tree.query_ball_point(prior.apply(b),chord)
        if len(rows)>64:continue
        candidates=[]
        for row in rows:
            v=prior.inv().apply(catalog[row])
            if v[2]<=0:continue
            J=jac(v);S=J@P@J.T+floor**2*np.eye(2)
            if ns*np.sqrt(np.linalg.eigvalsh(S)[-1])>maxwin:continue
            d=uv-project(v);cost=d@np.linalg.solve(S,d)
            if cost<=ns**2:candidates.append((cost,row))
        candidates.sort()
        if not candidates or len(candidates)>1 and candidates[1][0]-candidates[0][0]<=1:continue
        edges.append((candidates[0][0],i,candidates[0][1]))
    ids=set();pairs=[]
    for cost,i,row in sorted(edges):
        if row not in ids:ids.add(row);pairs.append((i,row))
    if len(pairs)<12:return None,len(pairs)
    # Independent optical-only Wahba SVD with iterative residual rejection.
    # Mirrors association principle, NOT the C# solver's full fallback.
    ia,ib=np.array(pairs).T
    def fit(ia,ib):
        U,_,V=np.linalg.svd(catalog[ib].T@obs[ia])
        return R.from_matrix(U@np.diag([1,1,np.linalg.det(U@V)])@V)
    q=fit(ia,ib)
    for gate in (216,108,54):
        e=np.linalg.norm(q.apply(obs[ia])-catalog[ib],axis=1)/A
        keep=e<gate;ia,ib=ia[keep],ib[keep]
        if len(ia)<12:return None,len(ia)
        q=fit(ia,ib)
    return q,len(ia)
errors=[];counts=[]
for k in range(40):
    field=k%2
    truth=fields[field]*R.from_rotvec(rng.normal(size=3)*np.deg2rad(.3))
    ids=rng.choice(np.arange(field*200,field*200+200),70,replace=False)
    obs=unit(truth.inv().apply(catalog[ids])+rng.normal(size=(70,3))*5*A)
    clutter=unit(np.c_[rng.uniform(-.15,.15,(10,2)),np.ones(10)])
    obs=np.vstack([obs,clutter])
    P=np.diag([25.,35.,40.])**2*A**2
    prior=truth*R.from_rotvec(unit(rng.normal(size=3))*50*A)
    q,count=solve(obs,prior,P)
    assert q is not None
    err=(q.inv()*truth).magnitude()/A
    errors.append(err);counts.append(count)
    assert err<25
wrong_obs=fields[1].inv().apply(catalog[200:270])
assert solve(wrong_obs,fields[0],P)[0] is None
assert solve(wrong_obs,fields[1],np.eye(3)*(120*A)**2)[0] is None
assert solve(np.empty((0,3)),fields[1],P)[0] is None
print(f'PASS: 40/40 synthetic new-field assisted associations; attitude RMS {np.sqrt(np.mean(np.square(errors))):.2f} arcsec, max {max(errors):.2f} arcsec; median verified {np.median(counts):.0f} IDs')
print('PASS: unrelated field, high uncertainty, and empty image rejected')
print('Independent Python reference only; C# bounded TRIAD/refinement and actual KSP integration require runtime tests.')
