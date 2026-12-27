using System;
using KerbalStarTracker.Core;

internal static partial class Program
{
    private static void TestController()
    {
        var b=new ControlEffectiveness(new V3(.02,-.4,.03),new V3(.28,.03,-.02),new V3(.02,.01,.5));
        var cfg=new ControlSettings();
        V3 cmd=new V3(.14,-.09,.03);
        Require((b.Invert(b.Apply(cmd))-cmd).Norm2<1e-24,"Calibrated axis inverse");
        bool rejected=false;
        try{new ControlEffectiveness(new V3(1,0,0),new V3(1,0,0),new V3(0,0,1));}catch(ArgumentException){rejected=true;}
        Require(rejected,"Singular calibration rejection");
        Q4 q=AxisAngle(new V3(1,2,3),123),target=(q*AxisAngle(new V3(.4,1,-.2),22)).Unit();
        var o=KSTQuaternionController.Compute(q,target,new V3(),b,cfg);
        var opposite=new Q4(-target.W,-target.X,-target.Y,-target.Z);
        Require((o.Command-KSTQuaternionController.Compute(q,opposite,new V3(),b,cfg).Command).Norm2<1e-25,"Quaternion sign invariance");
        V3 omega=new V3(.02,-.03,.01);
        Require(V3.Dot(b.Apply(KSTQuaternionController.Compute(q,q,omega,b,cfg).Command),omega)<0,"Rate damping sign");
        Require(KSTQuaternionController.Compute(q,q,new V3(),b,cfg).Command.Norm2<1e-24,"Zero command at equilibrium");
        Require(Math.Abs(o.ErrorDeg-22)<1e-9&&o.RateLimited,"Shortest rotation and rate bound");
        for(int i=0;i<1000;i++)
        {
            o=KSTQuaternionController.Compute(q,target,omega,b,cfg);
            Require(Math.Max(Math.Abs(o.Command.X),Math.Max(Math.Abs(o.Command.Y),Math.Abs(o.Command.Z)))<=cfg.MaxCommand+1e-12,"Bounded commands");
            omega=omega+b.Apply(o.Command)*.02;
            q=(q*NavMath.Exp(omega*.02)).Unit();
        }
        Require(Q4.DistanceDeg(q,target)<.01&&Math.Sqrt(omega.Norm2)<.01*NavMath.RadPerDeg,"Simulated attitude slew converges");
        // Measured positive/negative response in a skewed body frame with
        // a small constant disturbance and bias offset.
        V3 expected=b.Pitch*0.08,disturbance=new V3(.0003,.0002,-.0001),bias=new V3(.002,.003,.001);
        var pos=new PulseRateFit();var neg=new PulseRateFit();
        for(int i=1;i<20;i++){double t=.02*i;pos.Add(t,bias+(expected+disturbance)*t);neg.Add(t,bias+((expected*(-1))+disturbance)*t);}
        V3 ps,ns,col;
        Require(pos.TrySlope(out ps),"Positive fit");Require(neg.TrySlope(out ns),"Negative fit");
        Require(PulseRateFit.TryColumn(ps,ns,.08,.5,out col)&&(col-b.Pitch).Norm2<1e-23,"Bipolar measured response");
        Require(!PulseRateFit.TryColumn(ps,ps,.08,.5,out col),"Reject unopposed pulse");
        Console.WriteLine("PASS: quaternion controller, sign, calibrated inverse, damping, limits, convergence, bipolar fit");
    }

    private static void TestControlNavigation()
    {
        var g=new GyroSettings(0,0,0,250,0);
        var f=new DelayedMekf(new MekfSettings(g,20,.25,30,16.27));
        V3 w=new V3(.02,-.01,.03);Q4 id=new Q4(1,0,0,0);
        f.Push(new GyroSample(1,0,.02,w,false));
        Require(f.Measure(NavMath.Exp(w*.02),.02,KSTMekf.OpticalCovariance(id,1,3))=="INITIALIZED","MEKF initial");
        ControlNavigation n;string reason;
        Require(f.TryControlNavigation(.02,.065,0,75,out n,out reason),"Control can use same optical epoch");
        Require(f.TryControlNavigation(.04,.065,0,75,out n,out reason),"Control extrapolation from actual sensor epoch");
        Require(Math.Abs(n.SampleUT-.02)<1e-12&&Math.Abs(n.ExtrapolatedSeconds-.02)<1e-12,"Sample vs control timestamps");
        Require(Q4.DistanceDeg(n.Attitude,NavMath.Exp(w*.04))*3600<.001,"Quaternion control epoch");
        Require((n.Rate-w).Norm2<1e-20,"Bias corrected rate");
        Require(f.Current.UT==.02,"Control prediction never mutates persistent filter");
        Require(!f.TryControlNavigation(.13,.065,0,75,out n,out reason)&&reason=="GYRO_STALE","Stale gyro interlock");
        Require(!f.TryControlNavigation(.04,.065,10*NavMath.RadPerDeg,1,out n,out reason)&&reason=="CONTROL_PREDICTION_UNCERTAIN","Predicted covariance interlock");
        int reset=f.ResetSerial;f.Push(new GyroSample(2,.02,.04,w,true));
        Require(f.ResetSerial!=reset&&!f.TryControlNavigation(.04,.065,0,75,out n,out reason),"Saturation and filter reset interlock");
        Console.WriteLine("PASS: control snapshot, equal epoch, bounded prediction, read-only, stale/uncertain/saturated rejection");
    }
}
