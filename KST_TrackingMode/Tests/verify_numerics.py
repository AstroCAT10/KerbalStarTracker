"""Independent numerical checks of equations/algorithms used by the C# port.

This is NOT a C# compilation or integration test. Requires numpy, scipy.
"""
import numpy as np
from scipy.ndimage import median_filter, gaussian_filter
from scipy.spatial.transform import Rotation

def jacobi(a):
    a=a.copy()
    n=len(a); u=np.eye(n)
    for _ in range(100):
        p,q=max(((i,j) for i in range(n) for j in range(i+1,n)),key=lambda ij:abs(a[ij]))
        maximum=abs(a[p,q]);scale=max(abs(a[i,i]) for i in range(n))
        if maximum<=1e-15*max(scale,1e-30):break
        phi=.5*np.arctan2(2*a[p,q],a[q,q]-a[p,p])
        c,s=np.cos(phi),np.sin(phi)
        ap,aq,off=a[p,p],a[q,q],a[p,q]
        for k in range(n):
            if k in (p,q):continue
            x,y=a[k,p],a[k,q]
            a[k,p]=a[p,k]=c*x-s*y
            a[k,q]=a[q,k]=s*x+c*y
        a[p,p]=c*c*ap-2*c*s*off+s*s*aq
        a[q,q]=s*s*ap+2*c*s*off+c*c*aq
        a[p,q]=a[q,p]=0.
        x,y=u[:,p].copy(),u[:,q].copy()
        u[:,p]=c*x-s*y
        u[:,q]=s*x+c*y
    return np.diag(a),u

def wahba(b,r):
    h=r.T@b; z=np.cross(b,r).sum(0); tr=np.trace(h)
    k=np.zeros((4,4)); k[0,0]=tr;k[0,1:]=k[1:,0]=z
    k[1:,1:]=h+h.T-tr*np.eye(3)
    eig,u=jacobi(k);q=u[:,np.argmax(eig)]
    return Rotation.from_quat(q[[1,2,3,0]])

def med(image,radius):
    # Same compressed-rank/64-bin running median algorithm as Core.
    h,w=image.shape; values,rank=np.unique(image,return_inverse=True)
    rank=rank.reshape(h,w);ng=(len(values)+63)//64;side=2*radius+1; target=side*side//2+1
    xp=np.pad(np.arange(w),radius,mode="symmetric")
    yp=np.pad(np.arange(h),radius,mode="symmetric")
    out=np.empty_like(image)
    for y in range(h):
        rows=yp[y:y+side]; hist=np.bincount(rank[np.ix_(rows,xp[:side])].ravel(),minlength=len(values))
        coarse=np.zeros(ng,int)
        np.add.at(coarse,np.arange(len(values))>>6,hist)
        g=less=0
        for x in range(w):
            while less>=target:
                g-=1;less-=coarse[g]
            while less+coarse[g]<target:
                less+=coarse[g];g+=1
            k=g<<6;acc=less
            while acc+hist[k]<target:
                acc+=hist[k];k+=1
            out[y,x]=values[k]
            if x==w-1:break
            for ri,ai in zip(rank[rows,xp[x]],rank[rows,xp[x+side]]):
                if ri==ai:continue
                hist[ri]-=1;hist[ai]+=1
                rg,ag=ri>>6,ai>>6
                coarse[rg]-=1;coarse[ag]+=1
                if rg<g:less-=1
                if ag<g:less+=1
    return out

def centroid():
    y,x=np.mgrid[1:97,1:97];truth=np.array([47.37,51.68])
    a=np.rint(12+.015*x+.01*y+100*np.exp(-((x-truth[0])**2+(y-truth[1])**2)/(2*1.1**2)))
    r=a-median_filter(a,21,mode="reflect")
    noise=np.maximum(.75,1.4826*median_filter(abs(r),25,mode="reflect"))
    sm=gaussian_filter(r,.65,mode="reflect",radius=2)
    iy,ix=np.unravel_index(np.argmax(sm),sm.shape)
    cx,cy=x[iy,ix],y[iy,ix]; n0=noise[iy,ix]
    for _ in range(4):
        d2=(x-cx)**2+(y-cy)**2;an=r[(d2>=36)&(d2<=81)]
        offset=np.median(an);n=max(.75,n0,1.4826*np.median(abs(an-offset)))
        mask=d2<=16;s=r-offset
        weights=np.where(mask&(s>.5*n),s,0);flux=weights.sum()
        cx=(weights*x).sum()/flux;cy=(weights*y).sum()/flux
    return np.linalg.norm([cx-truth[0],cy-truth[1]])

if __name__=="__main__":
    rng=np.random.default_rng(42)
    b=np.c_[rng.uniform(-.17,.17,(80,2)),np.ones(80)];b/=np.linalg.norm(b,axis=1)[:,None]
    worst=0; svd_worst=0
    for i in range(300):
        a=rng.normal(size=3);a/=np.linalg.norm(a)
        angle=np.pi if i%10==0 else rng.uniform(0,2*np.pi)
        truth=Rotation.from_rotvec(a*angle)
        r=truth.apply(b)
        e=(truth.inv()*wahba(b,r)).magnitude()*180/np.pi*3600
        worst=max(worst,e)
        r+=rng.normal(scale=7*np.pi/(180*3600),size=r.shape);r/=np.linalg.norm(r,axis=1)[:,None]
        u,_,vt=np.linalg.svd(r.T@b)
        svd=Rotation.from_matrix(u@np.diag([1,1,np.linalg.det(u@vt)])@vt)
        e=(svd.inv()*wahba(b,r)).magnitude()*180/np.pi*3600
        svd_worst=max(svd_worst,e)
    assert worst<1e-5 and svd_worst<1e-5
    print(f"PASS: 300 Davenport trials incl. 180 deg; worst noiseless error {worst:.3g} arcsec; worst vs SVD with noise {svd_worst:.3g} arcsec")
    for image in [rng.integers(0,4097,(35,39)),rng.integers(0,4,(35,39)),np.zeros((35,39),int)]:
        for radius in (2,10,12):
            assert np.array_equal(med(image,radius),median_filter(image,2*radius+1,mode="reflect"))
    print("PASS: exact sliding median agrees with SciPy (9 cases, including repeated ranks and dark frame)")
    e=centroid();assert e<.1
    print(f"PASS: quantized Gaussian centroid error {e:.5f} px")
