using System;
using System.Collections.Generic;
using KerbalStarTracker.Core;
internal static class Program
{
    private static void Check(bool condition,string what){if(!condition)throw new Exception(what);}
    private static double UniformNormal(Random r)
    {return Math.Sqrt(-2*Math.Log(1-r.NextDouble()))*Math.Cos(2*Math.PI*r.NextDouble());}
    private static V3 Normal(Random r){return new V3(UniformNormal(r),UniformNormal(r),UniformNormal(r));}
    private static double Arcsec(Q4 a,Q4 b){return Q4.DistanceDeg(a,b)*3600;}
    private class Optical{public double UT,Arrival;public Q4 Q;}
    private static int Main()
    {
        try
        {
            TestQuaternionAndGyro();TestPrincipalUncertainty();TestUncertaintyGate();TestLongCoast();TestFusion();
            Console.WriteLine("PASS: KST navigation tests");return 0;
        }
        catch(Exception e){Console.Error.WriteLine(e);return 1;}
    }
    private static void TestQuaternionAndGyro()
    {
        Q4 q=NavMath.Exp(new V3(0,0,179.9*NavMath.RadPerDeg));
        var w=new V3(.02,-.03,.05);
        Q4 next=(q*NavMath.Exp(w*.1)).Unit();
        Check(Math.Sqrt((NavMath.IntervalRate(q,next,.1)-w).Norm2)<1e-12,"Quaternion increment across sign boundary");
        var em=new GyroEmulator(new GyroSettings(0,0,0,250,0),12);
        Check(Math.Sqrt((em.Measure(1,0,.02,w).Rate-w).Norm2)<1e-12,"Ideal gyro");
        Check(em.Measure(2,.02,.04,new V3(10,0,0)).Saturated,"Gyro saturation");
        Console.WriteLine("PASS: gyro ideal interval, quaternion sign, saturation");
    }
    private static double ArcsecRad {get{return NavMath.RadPerDeg/3600;}}
    private static Q4 Identity {get{return new Q4(1,0,0,0);}}
    private static void TestPrincipalUncertainty()
    {
        var g=new GyroSettings();
        // Correlated attitude errors: largest eigenvalue 7, not max diagonal 4.
        double a=ArcsecRad*ArcsecRad;
        var r=new double[,]{{4*a,3*a,0},{3*a,4*a,0},{0,0,a}};
        MekfState x=KSTMekf.Initialize(Identity,0,r,g);
        Check(Math.Abs(x.Attitude3SigmaMaxArcsec()-3*Math.Sqrt(7))<1e-9,
            "Principal axis includes covariance correlation");
        // Rotated diagonal covariance must yield the same principal value.
        var rotated=KSTMekf.OpticalCovariance(NavMath.Exp(new V3(.47,.32,.79)),1,3);
        x=KSTMekf.Initialize(Identity,0,rotated,g);
        Check(Math.Abs(x.Attitude3SigmaMaxArcsec()-9)<1e-9,"Mount rotation invariance");
        x.P[0,1]=x.P[1,0]=1; // finite but indefinite attitude block
        Check(double.IsPositiveInfinity(x.Attitude3SigmaMaxArcsec()),"Indefinite covariance fails closed");
        x.P[0,1]=double.NaN;
        Check(double.IsPositiveInfinity(x.Attitude3SigmaMaxArcsec()),"Nonfinite covariance fails closed");
        Console.WriteLine("PASS: principal covariance, rotated axes, invalid covariance");
    }
    private static void TestUncertaintyGate()
    {
        var g=new GyroSettings(30,0,0,250,0);
        // 60 arcsec threshold, zero process noise, actual constant bias.
        var f=new DelayedMekf(new MekfSettings(g,2,.25,60,16.27));
        var r=KSTMekf.OpticalCovariance(Identity,1,1);
        var actualBias=new V3(20,-10,5)*ArcsecRad;
        f.Push(new GyroSample(1,0,.1,actualBias,false));
        Check(f.Measure(Identity,.1,r)=="INITIALIZED","Initialize gate test");
        double uncertainty;
        Check(f.GetValidity(.1,.25,out uncertainty)==MekfValidity.VALID,"Initially valid");
        for(int k=1;k<100;k++)
            f.Push(new GyroSample(k+1,k*.1,(k+1)*.1,actualBias,false));
        Check(f.GetValidity(10,.25,out uncertainty)==MekfValidity.UNCERTAINTY_EXCEEDED,
            "Covariance gate crosses before old 30s time limit");
        Check(f.Current!=null&&f.AcceptedOptical==1,"Invalid output retains estimator");
        double before=uncertainty;
        Check(f.Measure(NavMath.Exp(new V3(.1,0,0)),9.7,r)=="OPTICAL_REJECTED_NIS",
            "Uncertainty gate does not bypass NIS");
        Check(f.GetValidity(10,.25,out uncertainty)==MekfValidity.UNCERTAINTY_EXCEEDED&&
            Math.Abs(uncertainty-before)<1e-9,"Outlier leaves state unchanged");
        Check(f.Measure(Identity,9.85,r)=="OPTICAL_ACCEPTED","Delayed reacquisition corrects, not initializes");
        Check(f.GetValidity(10,.25,out uncertainty)==MekfValidity.VALID,"Recover below threshold");
        Check(f.AcceptedOptical==2&&Math.Sqrt((f.Current.Bias-actualBias).Norm2)/ArcsecRad<.1,
            "Bias learned through ordinary update");
        Check(f.GetValidity(10.3,.25,out uncertainty)==MekfValidity.GYRO_STALE,"Stale gyro still invalid");
        f.Push(new GyroSample(101,10,10.1,new V3(),true));
        Check(f.Current==null&&!f.IsUsable(10.1,.25),"Saturation discards broken continuity");
        Check(f.GetValidity(10.1,.25,out uncertainty)==MekfValidity.WAIT_OPTICAL,"Wait for optical after fault");
        Console.WriteLine("PASS: covariance crossing, retained state, NIS rejection, delayed recovery, stale and saturated gyro");
    }
    private static void TestLongCoast()
    {
        var g=new GyroSettings(30,0,0,250,0);
        var f=new DelayedMekf(new MekfSettings(g,2,.25,300,16.27));
        var r=KSTMekf.OpticalCovariance(Identity,1,1);
        var actualBias=new V3(-6,63,51)*ArcsecRad;
        const double dt=.1;
        for(int k=0;k<1800;k++)
        {
            f.Push(new GyroSample(k+1,k*dt,(k+1)*dt,actualBias,false));
            // Learn bias over the first 30 s, then a 150 s blackout (well
            // beyond both the old age threshold and finite history buffer).
            if(k==0||(k<300&&(k+1)%10==0))
            {
                string result=f.Measure(Identity,(k+1)*dt,r);
                Check(result==(k==0?"INITIALIZED":"OPTICAL_ACCEPTED"),"Learn constant bias");
            }
        }
        double u;
        Check(f.GetValidity(180,.25,out u)==MekfValidity.VALID,"Long coast remains valid if covariance allows");
        int n=f.AcceptedOptical;
        var oldBias=f.Current.Bias;
        Check(Math.Sqrt((oldBias-actualBias).Norm2)/ArcsecRad<.1,"Bias retained over 150 s");
        Check(f.Measure(Identity,179.85,r)=="OPTICAL_ACCEPTED","No time-triggered reinitialization");
        Check(f.AcceptedOptical==n+1&&f.IsUsable(180,.25),"Reacquisition after history trimming");
        Check(Math.Sqrt((f.Current.Bias-oldBias).Norm2)/ArcsecRad<.1,"No bias reset");
        Console.WriteLine("PASS: 150 s optical blackout stays valid with low uncertainty; bias retained");
    }
    private static void TestFusion()
    {
        var g=new GyroSettings();var cfg=new MekfSettings(g,20,.25,300,16.27);
        var em=new GyroEmulator(g,2026);var rng=new Random(31);
        var delayed=new DelayedMekf(cfg);var timely=new DelayedMekf(cfg);
        var rz=KSTMekf.OpticalCovariance(new Q4(1,0,0,0),1,3);
        var toDelayed=new Queue<Optical>();var toTimely=new Queue<Optical>();
        const double dt=.02,delay=.37;int index=0;double nextOpt=.207;
        Q4 truth=NavMath.Exp(new V3(0,0,179*NavMath.RadPerDeg));
        Q4 openLoop=truth;
        double lastErr=0,sum=0;int n=0,accepted=0,rejected=0;
        for(int k=0;k<3500;k++)
        {
            double start=k*dt,end=(k+1)*dt;
            V3 rate=new V3(.014*Math.Sin(.14*start),.019*Math.Cos(.11*start),.023);
            Q4 q0=truth;truth=(truth*NavMath.Exp(rate*dt)).Unit();
            GyroSample sample=em.Measure(k+1,start,end,NavMath.IntervalRate(q0,truth,dt));
            delayed.Push(sample);timely.Push(sample);
            openLoop=(openLoop*NavMath.Exp(sample.Rate*dt)).Unit();
            if(nextOpt<=end+1e-10)
            {
                if(nextOpt<20||nextOpt>40)
                {
                    Q4 q=(q0*NavMath.Exp(rate*(nextOpt-start))).Unit();
                    V3 noise=Normal(rng);noise=new V3(noise.X,noise.Y,3*noise.Z)*(NavMath.RadPerDeg/3600);
                    q=(q*NavMath.Exp(noise)).Unit();
                    if(index==10)q=(q*NavMath.Exp(new V3(.05,0,0))).Unit(); // gross outlier
                    var ob=new Optical{UT=nextOpt,Arrival=nextOpt+delay,Q=q};toTimely.Enqueue(ob);toDelayed.Enqueue(ob);index++;
                }
                nextOpt+=1;
            }
            while(toTimely.Count>0&&toTimely.Peek().UT<=end)
            {Optical m=toTimely.Dequeue();timely.Measure(m.Q,m.UT,rz);}
            while(toDelayed.Count>0&&toDelayed.Peek().Arrival<=end)
            {
                Optical m=toDelayed.Dequeue();string status=delayed.Measure(m.Q,m.UT,rz);
                if(status=="INITIALIZED"||status=="OPTICAL_ACCEPTED")accepted++;
                if(status=="OPTICAL_REJECTED_NIS")rejected++;
            }
            MekfState x=delayed.Current;
            if(x!=null&&end>45&&end<69)
            {lastErr=Arcsec(x.Q,truth);sum+=lastErr*lastErr;n++;}
            if(x!=null && toDelayed.Count==0 && toTimely.Count==0 && timely.Current!=null)
            {
                Check(Arcsec(x.Q,timely.Current.Q)<.001,"Delayed vs timely replay");
                Check(Math.Sqrt((x.Bias-timely.Current.Bias).Norm2)<1e-12,"Delayed replay bias parity");
            }
        }
        var state=delayed.Current;
        double err=Arcsec(state.Q,truth),biasErr=Math.Sqrt((state.Bias-em.DiagnosticBias).Norm2)*3600/NavMath.RadPerDeg;
        Console.WriteLine("Optical accepted {0}, NIS rejected {1}, post-blackout RMS {2:F3} arcsec, final {3:F3} arcsec, bias error {4:F3} deg/h, unaided drift {5:F2} arcsec",accepted,rejected,Math.Sqrt(sum/n),err,biasErr,Arcsec(openLoop,truth));
        Check(accepted>=40&&rejected>=1&&err<20&&biasErr<20,"Fusion accuracy and rejection");
        Check(delayed.Measure(truth,1,rz)=="DUPLICATE_OR_OLD","Old optical frame discarded");
        delayed.Push(new GyroSample(3501,70,70.02,new V3(),true));
        Check(delayed.Current==null&&!delayed.IsUsable(70.02,.25),"Saturation invalidates filter");
    }
}
