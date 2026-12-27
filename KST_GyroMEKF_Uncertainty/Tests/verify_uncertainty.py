"""Independent numerical checks of the covariance gate (not a C# runtime test).

Stationary, small-angle six-state exact linear reference, using arcseconds
and arcseconds/second rather than the plugin's radians and radians/second.
"""
import numpy as np

def principal_3sigma(P):
    e = np.linalg.eigvalsh(P[:3, :3])
    if not np.isfinite(e).all() or e[0] < -1e-12 * max(1., e[-1]):
        return np.inf
    return 3 * np.sqrt(max(0., e[-1]))

def jacobi_max_3sigma(A):
    """Translation of the normalized 3x3 Jacobi algorithm for cross-checks."""
    scale = np.max(np.abs(A))
    if scale == 0:
        return 0.
    a = A.copy() / scale
    for _ in range(100):
        p, q = max(((i,j) for i in range(3) for j in range(i+1,3)),
                   key=lambda ij: abs(a[ij]))
        if abs(a[p,q]) <= 1e-15 * max(np.max(np.abs(np.diag(a))), 1e-30):
            break
        phi = .5*np.arctan2(2*a[p,q],a[q,q]-a[p,p])
        c,s = np.cos(phi),np.sin(phi)
        ap,aq,off = a[p,p],a[q,q],a[p,q]
        for k in range(3):
            if k not in (p,q):
                x,y=a[k,p],a[k,q]
                a[k,p]=a[p,k]=c*x-s*y
                a[k,q]=a[q,k]=s*x+c*y
        a[p,p]=c*c*ap-2*c*s*off+s*s*aq
        a[q,q]=s*s*ap+2*c*s*off+c*c*aq
        a[p,q]=a[q,p]=0.
    e=np.diag(a)
    return 3*np.sqrt(max(e))*np.sqrt(scale)

rng=np.random.default_rng(2026)
A=np.array([[4.,3.,0.],[3.,4.,0.],[0.,0.,1.]])
assert np.isclose(jacobi_max_3sigma(A),3*np.sqrt(7))
for scale in (1e-24, 1e-10, 1., 1e10):
    for _ in range(100):
        B=rng.normal(size=(3,3));C=scale*(B@B.T)
        expected=3*np.sqrt(np.linalg.eigvalsh(C)[-1])
        assert np.isclose(jacobi_max_3sigma(C),expected,rtol=1e-12,atol=0)
print("PASS: correlated covariance; 400 scaled positive semidefinite matrices")

H=np.hstack((np.eye(3),np.zeros((3,3))))
R=np.eye(3)
I=np.eye(6)
P0=np.diag([1.]*3+[30.**2]*3)
def propagate(s,dt,omega):
    attitude,bias,P=s
    F=I.copy();F[:3,3:]=-dt*np.eye(3)
    return attitude+(omega-bias)*dt,bias,F@P@F.T

def correct(s,optical):
    att,bias,P=s
    innovation=optical-att
    S=H@P@H.T+R
    nis=innovation@np.linalg.solve(S,innovation)
    if nis>16.27:return s,False
    K=np.linalg.solve(S,H@P).T
    dx=K@innovation
    T=I-K@H
    return (att+dx[:3],bias+dx[3:],T@P@T.T+K@R@K.T),True

s=(np.zeros(3),np.zeros(3),P0.copy())
bias=np.array([20.,-10.,5.])
s=propagate(s,9.75,bias)
bad=principal_3sigma(s[2])
assert bad>60
r,accepted=correct(s,np.array([20626.,0.,0.]))
assert not accepted and r is s
s,accepted=correct(s,np.zeros(3))
assert accepted
s=propagate(s,.15,bias)
good=principal_3sigma(s[2])
assert good<60 and np.linalg.norm(s[1]-bias)<.1
print(f"PASS: uncertainty {bad:.1f} > 60 arcsec; outlier rejected; delayed recovery {good:.2f} arcsec")

# A constant bias can be precisely learned, so optical age alone cannot
# decide availability. No process noise in this deliberately ideal test.
bias=np.array([-6.,63.,51.])
s=(np.zeros(3),np.zeros(3),P0.copy())
for _ in range(30):
    s,accepted=correct(propagate(s,1.,bias),np.zeros(3))
    assert accepted
old=s[1].copy()
s=propagate(s,149.85,bias)
coasting=propagate(s,.15,bias)
coast_unc=principal_3sigma(coasting[2])
assert coast_unc<300
s,accepted=correct(s,np.zeros(3))
assert accepted
s=propagate(s,.15,bias)
assert np.linalg.norm(s[1]-old)<.1 and principal_3sigma(s[2])<300
print(f"PASS: 150-second coast still usable ({coast_unc:.2f} arcsec < 300); bias retained")
print("All independent numerical reference checks passed. Compile/run C# tests separately.")
