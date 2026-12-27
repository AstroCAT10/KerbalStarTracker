"""Independent numerical model of the C# tracking logic (not a C# run).
Usage: python verify_tracking.py path/to/KST_star_catalog.csv
Dependencies: numpy, scipy, pandas. Uses truth only to simulate/score frames.
"""
import sys, numpy as np, pandas as pd
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

def unit(v): return v/np.linalg.norm(v,axis=-1,keepdims=True)
def chord(d):return 2*np.sin(np.deg2rad(d)/2)
def distance(a,b):return np.rad2deg((a.inv()*b).magnitude())
def wahba(b,r):
    u,_,vt=np.linalg.svd(r.T@b)
    return R.from_matrix(u@np.diag([1,1,np.linalg.det(u@vt)])@vt)
def basis(a,b):
    a=unit(a);b=unit(b-a*np.dot(a,b))
    return np.column_stack((a,b,np.cross(a,b)))
def triad(a,b,r,s):return R.from_matrix(basis(r,s)@basis(a,b).T)
def angle(a,b):return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(a,b)),np.dot(a,b)))
def select_unique(rows,dist,obs=None):
    if obs is None:obs=np.arange(len(rows))
    used_r=set();used_o=set();out=[]
    for i in np.lexsort((rows,obs,dist)):
        if rows[i] in used_r or obs[i] in used_o:continue
        used_r.add(rows[i]);used_o.add(obs[i]);out.append(i)
    return np.asarray(out,dtype=int)
class Solver:
    def __init__(self,v):
        self.v=v;self.tree=cKDTree(v)
    def assoc(self,b,q,gate):
        ds,rows=self.tree.query(q.apply(b),distance_upper_bound=chord(gate))
        o=np.flatnonzero(np.isfinite(ds)); rows=rows[o];ds=ds[o]
        k=select_unique(rows,ds,o)
        return o[k],rows[k],3600*np.rad2deg(2*np.arcsin(ds[k]/2))
    def refine(self,b,q):
        for gate in [.06,.03,.015,.015]:
            i,j,_=self.assoc(b,q,gate)
            if len(i)<3:return None
            q=wahba(b[i],self.v[j])
        i,j,_=self.assoc(b,q,.015)
        if len(i)<max(12,int(np.ceil(.25*len(b)))):return None
        q=wahba(b[i],self.v[j]);i,j,e=self.assoc(b,q,.015)
        if len(i)<max(12,int(np.ceil(.35*len(b)))):return None
        eig=np.linalg.eigvalsh(len(i)*np.eye(3)-b[i].T@b[i])
        rms=np.sqrt(np.mean(e*e))
        if rms>28.8 or eig[0]/eig[-1]<1e-5:return None
        return q,j,rms
    def track(self,b,prior,ut):
        last,rows,lastut,older,olderut=prior
        dt=ut-lastut
        if not 0<dt<=5:return None
        predictions=[]
        if older is not None and .001<=lastut-olderut<=5 and dt/(lastut-olderut)<=3:
            step=(older.inv()*last).as_rotvec()*dt/(lastut-olderut)
            if np.rad2deg(np.linalg.norm(step))<=30:
                predictions.append(('CONSTANT_RATE',last*R.from_rotvec(step)))
        if not predictions or distance(predictions[0][1],last)>.001:predictions.append(('LAST_ATTITUDE',last))
        winners=[]
        for label,p in predictions:
            camera=p.inv().apply(self.v[rows]);D=np.sum((b[:,None,:]-camera[None,:,:])**2,axis=2)
            i,j=np.nonzero((D<=chord(.35)**2)&(camera[None,:,2]>0))
            k=select_unique(rows[j],D[i,j],i);i=i[k];j=rows[j[k]]
            if len(i)<8:continue
            need=max(8,int(np.ceil(.35*len(i)))); B=b[i]; A=self.v[j]
            opts=[]
            def score(q):
                if distance(q,p)>3:return
                d=np.sum((q.apply(B)-A)**2,axis=1);good=d<=chord(.06)**2
                if good.sum()>=need:opts.append((int(good.sum()),d[good].sum(),q))
            score(p);score(wahba(B,A))
            attempts=0
            for k in range(1,min(24,len(i))):
                for l in range(k):
                    if attempts>=64:break
                    av=angle(B[l],B[k])
                    if av<6 or abs(av-angle(A[l],A[k]))>.06:continue
                    attempts+=1;score(triad(B[l],B[k],A[l],A[k]))
                if attempts>=64:break
            refined=[]
            for _,__,q in sorted(opts,key=lambda x:(-x[0],x[1])):
                if len(refined)>=6:break
                g=np.sum((q.apply(B)-A)**2,axis=1)<=chord(.06)**2
                if g.sum()<need:continue
                q=wahba(B[g],A[g])
                if distance(q,p)>3 or any(distance(q,x)<.005 for x in refined):continue
                refined.append(q)
                fit=self.refine(b,q)
                if fit is None:continue
                q,jj,rms=fit
                if distance(q,p)>3 or len(set(jj)&set(rows))<need:continue
                winners.append((q,jj,rms,label))
        if not winners:return None
        winners.sort(key=lambda x:(-len(x[1]),x[2]))
        best=winners[0]
        if any(distance(x[0],best[0])>.25 and len(x[1])>=len(best[1])-3 for x in winners[1:]):return None
        return best

def frame(v,q,rng):
    c=q.inv().apply(v)
    good=np.flatnonzero((c[:,2]>0)&(np.abs(c[:,0])<=c[:,2]*np.tan(np.deg2rad(9.7)))&(np.abs(c[:,1])<=c[:,2]*np.tan(np.deg2rad(9.7))))
    good=good[rng.random(len(good))>.06][:70]
    b=unit(c[good]+rng.normal(0,np.deg2rad(5/3600),(len(good),3)))
    clutter=unit(np.c_[rng.uniform(-.17,.17,(10,2)),np.ones(10)])
    b=np.vstack([b,clutter]);ids=np.r_[good,np.full(10,-1)]
    # random interleaving; keep all 80
    o=rng.permutation(len(b));return b[o],ids[o]
def seed(v,b,ids,ut):
    good=ids>=0
    return (wahba(b[good],v[ids[good]]),ids[good],ut,None,ut)
def main():
    t=pd.read_csv(sys.argv[1]);good=(t.IndependentViews>=2)&(t.RMSScatter_arcsec<=60)&(t.MedianFlux_DN>0)&(t.AmbiguousFrames==0)
    v=unit(t.loc[good,['X','Y','Z']].to_numpy()); solver=Solver(v); rng=np.random.default_rng(173)
    print(f"Catalog: {len(v)} vectors")
    counts=[];errors=[]
    for name,axis,step,start in [('stationary',[1,0,0],0,R.identity()),('slew',[1,.5,.3],.18,R.random(random_state=rng)),('roll',[0,0,1],1.2,R.from_rotvec([0,0,np.deg2rad(179)]))]:
        axis=unit(np.array(axis,float));prior=None;passed=0
        for k in range(10):
            q=start*R.from_rotvec(axis*np.deg2rad(step*k))
            b,ids=frame(v,q,rng)
            if prior is None:prior=seed(v,b,ids,k);continue
            got=solver.track(b,prior,k)
            if got is None:raise AssertionError((name,k,'tracking lost'))
            fit,rows,rms,label=got;err=distance(q,fit)*3600
            assert err<30,(name,k,err)
            errors.append(err);passed+=1
            prior=(fit,rows,k,prior[0],prior[2])
        counts.append(passed)
        q=start*R.from_rotvec([0,np.pi/2,0]);b,_=frame(v,q,rng)
        assert solver.track(b,prior,10) is None,(name,'false lock')
        assert solver.track(b,prior,20) is None
        print(f"{name}: {passed}/9 tracking frames, unrelated field rejected, stale prior rejected")
    print(f"PASS: {sum(counts)} tracked frames, RMS error {np.sqrt(np.mean(np.square(errors))):.3f} arcsec, max {max(errors):.3f} arcsec")
    print("Initial prior seeded using known simulated associations; no C# code or lost-in-space fallback was executed.")
if __name__=='__main__':main()
