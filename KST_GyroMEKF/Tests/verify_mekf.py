"""Independent numerical reference, not a C# runtime test."""
import numpy as np
from scipy.spatial.transform import Rotation as R
from collections import deque

A = np.pi / 180 / 3600
D = np.pi / 180
dt = .02
rng = np.random.default_rng(2026)
arw = .05 * D / 60
bw = 10 * D / 3600 / 60
lsb = .0001 * D
P0 = np.diag([A*A,A*A,9*A*A]+[ (30*A)**2]*3)
C = np.diag([A*A,A*A,9*A*A])
Qc = np.diag([arw**2 + lsb**2*dt/12]*3 + [bw*bw]*3)
I = np.eye(6)

def skew(v):
    x,y,z = v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])

def exp_small(F,h):
    a=F*h; a2=a@a; a3=a2@a
    return I+a+a2/2+a3/6+a3@a/24

def advance(state, rate, end):
    q,b,P,t=state
    h=end-t
    if h<1e-12: return state
    w=rate-b
    F=np.zeros((6,6));F[:3,:3]=-skew(w);F[:3,3:]=-np.eye(3)
    Phi=exp_small(F,h);H=exp_small(F,h/2)
    Qd=h/6*(Qc+4*H@Qc@H.T+Phi@Qc@Phi.T)
    P=Phi@P@Phi.T+Qd
    return q*R.from_rotvec(w*h), b, (P+P.T)/2, end

def correct(state,optical):
    q,b,P,t=state
    z=(q.inv()*optical).as_rotvec()
    S=P[:3,:3]+C
    nis=z@np.linalg.solve(S,z)
    if nis>16.27:return state,False
    K=np.linalg.solve(S,P[:,:3].T).T
    dx=K@z
    J=I.copy();J[:,:3]-=K
    P=J@P@J.T+K@C@K.T
    v=dx[:3];a=np.linalg.norm(v);W=skew(v)
    # Series adequate for the arcsecond-level correction, exact in C#.
    Jr=np.eye(3)-(.5-a*a/24)*W+(1/6-a*a/120)*W@W
    G=I.copy();G[:3,:3]=Jr
    P=G@P@G.T
    return (q*R.from_rotvec(v),b+dx[3:],(P+P.T)/2,t),True

samples=[]
def replay(state,end):
    for st,et,rate in samples:
        if end<=state[3]+1e-12:break
        if et<=state[3]+1e-12:continue
        if st>state[3]+1e-9:raise ValueError('gap')
        state=advance(state,rate,min(et,end))
    assert abs(state[3]-end)<1e-8
    return state

def measurement(anchor,optical,ut):
    if anchor is None:
        return (optical,np.zeros(3),P0.copy(),ut),True
    trial=replay(anchor,ut)
    updated,ok=correct(trial,optical)
    return (updated if ok else anchor),ok

def err(q,truth):return (q.inv()*truth).magnitude()/A

truth=R.from_rotvec([0,0,179*D]);openloop=truth
bias=30*A*rng.normal(size=3)
a0=a1=None
pending=deque()
next_opt=.207
accepted=rejected=0
post=[]
parity=0.
for i in range(3500):
    st=i*dt;et=(i+1)*dt
    w=np.array([.014*np.sin(.14*st),.019*np.cos(.11*st),.023])
    q0=truth;truth=q0*R.from_rotvec(w*dt)
    b0=bias.copy();bias+=bw*np.sqrt(dt)*rng.normal(size=3)
    m=np.round((w+(bias+b0)/2+arw/np.sqrt(dt)*rng.normal(size=3))/lsb)*lsb
    samples.append((st,et,m))
    openloop=openloop*R.from_rotvec(m*dt)
    if next_opt<=et:
        if next_opt<20 or next_opt>40:
            opt=q0*R.from_rotvec(w*(next_opt-st))*R.from_rotvec(A*np.array([1,1,3])*rng.normal(size=3))
            if 10<next_opt<11:opt=opt*R.from_rotvec([.05,0,0])
            a0,_=measurement(a0,opt,next_opt)
            pending.append((next_opt,opt))
        next_opt+=1
    while pending and pending[0][0]+.37<=et:
        ut,opt=pending.popleft()
        a1,ok=measurement(a1,opt,ut)
        accepted+=ok;rejected+=not ok
    if a1 is not None and (i%25==0 or i==3499):
        # Only replay from the last accepted optical epoch; reference implementation.
        x=replay(a1,et)
        if et>45 and et<69:post.append(err(x[0],truth))
        if not pending and abs(a0[3]-a1[3])<1e-9:
            y=replay(a0,et)
            parity=max(parity,err(x[0],y[0]))
            assert np.max(np.abs(x[2]-y[2]))<1e-15
x=replay(a1,70.)
print(f'Accepted optical updates: {accepted}; rejected: {rejected}')
print(f'Max timely/delayed discrepancy: {parity:.9f} arcsec')
print(f'Post-blackout RMS attitude error: {np.sqrt(np.mean(np.square(post))):.3f} arcsec')
print(f'Final error: {err(x[0],truth):.3f} arcsec; final bias error: {np.linalg.norm(x[1]-bias)/A:.3f} deg/h')
print(f'Unaided gyro drift: {err(openloop,truth):.1f} arcsec')
assert accepted>=40 and rejected>=1 and parity<.001 and err(x[0],truth)<20
assert np.linalg.eigvalsh(x[2]).min()>0
print('PASS (independent Python reference; actual C# not executed)')
