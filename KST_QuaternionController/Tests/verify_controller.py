"""Independent units, sign, calibration and closed-loop numerical check.
Not a C# execution, KSP physics simulation, or guarantee of flight performance.
"""
import numpy as np
from scipy.spatial.transform import Rotation
rng=np.random.default_rng(125)
d=np.pi/180
# An arbitrary mounting (including sign/permutation) and unequal response.
B=np.array([[.02,.28,.02],[-.4,.03,.01],[.03,-.02,.5]])
pulse=.03
T=np.arange(.07,.44,.02)
estimated=[]
for i in range(3):
    plus=B[:,i]*pulse; offset=np.array([.001,.0005,-.0003])
    vp=T[:,None]*(plus+offset)+rng.normal(0,0.0001,(len(T),3))
    vm=T[:,None]*(-plus+offset)+rng.normal(0,0.0001,(len(T),3))
    estimated.append((np.polyfit(T,vp,1)[0]-np.polyfit(T,vm,1)[0])/(2*pulse))
Bhat=np.array(estimated).T
def clamp(v,n):
    return v*min(1,n/max(np.linalg.norm(v),1e-100))
def control(q,target,rate):
    e=(q.inv()*target).as_rotvec()
    wd=clamp(.8*e,2*d)
    a=clamp(2.5*(wd-rate),4*d)
    u=np.linalg.solve(Bhat,a)
    u*=min(1,.35/max(np.max(np.abs(u)),1e-100))
    return u
assert np.linalg.norm(Bhat-B)/np.linalg.norm(B)<.05
for angle in [10,22,45]:
    q=Rotation.from_rotvec(np.array([.4,-.1,.3]))
    goal=q*Rotation.from_rotvec(np.array([.4,1,-.2])/np.linalg.norm([.4,1,-.2])*angle*d)
    rate=np.array([.1,-.05,.02])*d
    for i in range(2000):
        u=control(q,goal,rate)
        assert np.max(np.abs(u))<=.35+1e-10
        rate+=B@u*.02
        q=q*Rotation.from_rotvec(rate*.02)
    error=(q.inv()*goal).magnitude()/d
    print(f'PASS: {angle}° slew, final error {error:.6f}°, rate {np.linalg.norm(rate)/d:.6f}°/s')
    assert error<.03
print(f'PASS: noisy bipolar matrix estimate, relative error {np.linalg.norm(Bhat-B)/np.linalg.norm(B):.2%}')
