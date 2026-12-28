using System;
using System.Globalization;

namespace KerbalStarTracker.Core
{
    // All vectors are body-relative, expressed in the same numerical galaxy
    // axes as the star catalog. SI units, time in simulation UT seconds.
    public struct OrbitalState
    {
        public readonly double UT, Mu;
        public readonly V3 R, V;
        public readonly string Body;
        // Optional diagnostics: difference between synchronized orbit state
        // and the separately refreshed live physics fields. Never used for
        // target construction or as an extra acceptance condition.
        public readonly double LivePositionDifferenceM, LiveVelocityDifferenceMS;
        public OrbitalState(double ut,V3 r,V3 v,double mu,string body,
            double livePositionDifferenceM=double.NaN,double liveVelocityDifferenceMS=double.NaN)
        {
            UT=ut;R=r;V=v;Mu=mu;Body=body;
            LivePositionDifferenceM=livePositionDifferenceM;LiveVelocityDifferenceMS=liveVelocityDifferenceMS;
            Validate(ut);
        }
        public void Validate(double ut)
        {
            if(!NavMath.Finite(UT)||!NavMath.Finite(ut)||Math.Abs(UT-ut)>1e-6||
                !NavMath.Finite(R)||!NavMath.Finite(V)||!NavMath.Finite(Mu)||
                !(R.Norm2>1&&V.Norm2>1e-6&&Mu>0)||!NavMath.Finite(R.Norm2)||
                !NavMath.Finite(V.Norm2)||string.IsNullOrEmpty(Body))
                throw new ArgumentException("Invalid/stale orbital state");
            double sin2=V3.Cross(R,V).Norm2/(R.Norm2*V.Norm2);
            if(!NavMath.Finite(sin2)||sin2<1e-8)throw new ArgumentException("Near-radial orbit: frame undefined");
        }
        public V3 Gravity {get{return R*(-Mu/(R.Norm2*Math.Sqrt(R.Norm2)));}}
    }
    // A replaceable translational-navigation interface, independent of MEKF.
    // A provider must supply a fresh state at the requested epoch or throw.
    public interface IOrbitalStateSource { OrbitalState Read(double ut); }
    public enum OrbitalPointing
    {
        Prograde=0,Retrograde=1,Normal=2,AntiNormal=3,RadialOut=4,RadialIn=5,
        Nadir=6,Zenith=7,Transverse=8,AntiTransverse=9
    }

    public struct OrbitalTarget
    {
        public readonly Q4 Q; // desired gyro -> galaxy
        public readonly V3 Rate, Acceleration; // desired gyro right tangent
        public readonly V3 Nose,Top,Radial,Transverse,Normal;
        public OrbitalTarget(Q4 q,V3 rate,V3 acc,V3 nose,V3 top,V3 radial,V3 transverse,V3 normal)
        {Q=q;Rate=rate;Acceleration=acc;Nose=nose;Top=top;Radial=radial;Transverse=transverse;Normal=normal;}
    }

    public static class KSTOrbitFrame
    {
        // P is a synthetic pointing frame, +Z nose and +Y roll/top datum.
        // qGP maps real gyro G axes to P, not the other way around.
        // KSP/Unity numerical coordinates are left-handed physically. Numeric
        // cross and Q4 rotation remain internally consistent. The stock-like
        // positive normal is v cross r, opposite the rotation generator h.
        public static OrbitalTarget Target(OrbitalState s,OrbitalPointing mode,Q4 qGP,double rollRad)
        {
            s.Validate(s.UT);
            if(!NavMath.Finite(rollRad)||Math.Abs(rollRad)>2*Math.PI)
                throw new ArgumentException("Invalid orbital roll");
            qGP=qGP.Unit();
            V3 r=s.R,v=s.V;
            double radius=Math.Sqrt(r.Norm2), speed=Math.Sqrt(v.Norm2);
            V3 h=V3.Cross(r,v);
            double hm=Math.Sqrt(h.Norm2);
            V3 k=h*(1/hm),R=r*(1/radius),T=V3.Cross(k,R).Unit();
            V3 normal=k*(-1),P=v*(1/speed);
            // Local vertical rotation rate and derivative (two-body coast).
            double rdot=V3.Dot(R,v), w=hm/r.Norm2, wd=-2*rdot/radius*w;
            double wv=s.Mu*hm/(radius*r.Norm2*v.Norm2);
            double vdot=V3.Dot(v,s.Gravity)/speed;
            double wvd=wv*(-3*rdot/radius-2*vdot/speed);
            V3 nose,top=normal;
            switch(mode)
            {
                case OrbitalPointing.Prograde: nose=P;w=wv;wd=wvd;break;
                case OrbitalPointing.Retrograde: nose=P*(-1);w=wv;wd=wvd;break;
                // KSP-like velocity-perpendicular radial outward/inward.
                case OrbitalPointing.RadialOut: nose=(R-P*V3.Dot(R,P)).Unit();w=wv;wd=wvd;break;
                case OrbitalPointing.RadialIn: nose=(R-P*V3.Dot(R,P)).Unit()*(-1);w=wv;wd=wvd;break;
                case OrbitalPointing.Nadir: nose=R*(-1);break;
                case OrbitalPointing.Zenith: nose=R;break;
                case OrbitalPointing.Transverse: nose=T;break;
                case OrbitalPointing.AntiTransverse: nose=T*(-1);break;
                // Keep a radial roll datum even though the nose is inertially
                // fixed in the two-body model: reference still rotates.
                case OrbitalPointing.Normal: nose=normal;top=R;break;
                case OrbitalPointing.AntiNormal: nose=normal*(-1);top=R;break;
                default: throw new ArgumentException("Unknown orbital pointing");
            }
            V3 z=nose.Unit(), y=(top-z*V3.Dot(top,z)).Unit(),x=V3.Cross(y,z).Unit();
            Q4 qPI=(Q4.FromColumns(x,y,z)*NavMath.Exp(new V3(0,0,rollRad))).Unit();
            Q4 q=(qPI*qGP).Unit();
            V3 omega=q.Inverse().Rotate(k*w),alpha=q.Inverse().Rotate(k*wd);
            if(!NavMath.Finite(omega)||!NavMath.Finite(alpha))throw new ArgumentException("Invalid orbital derivatives");
            return new OrbitalTarget(q,omega,alpha,qPI.Rotate(new V3(0,0,1)),qPI.Rotate(new V3(0,1,0)),R,T,normal);
        }
    }

    // Smooth moving-frame capture: q_ref = q_orbit * Exp(phi * k(t)).
    // phi = Log(q_orbit(t0)^-1 * q_initial), k decays from 1 to 0 with a
    // quintic. At completion the moving reference continues indefinitely;
    // no switch to inertial hold and no discontinuity of q/rate/acceleration.
    public sealed class OrbitalAttitudeGuidance : IAttitudeGuidance
    {
        private readonly IOrbitalStateSource source;
        private readonly Q4 qGP;
        private readonly V3 phi;
        private readonly double roll,rateLimit,accelLimit,positionTolerance,velocityTolerance;
        private OrbitalState last;
        private bool haveLast;
        public OrbitalPointing Pointing {get;private set;}
        public string Kind {get{return "ORBITAL_"+Pointing.ToString().ToUpperInvariant();}}
        public double StartUT {get;private set;}
        public double Duration {get;private set;}
        public double CaptureAngleRad {get{return Math.Sqrt(phi.Norm2);}}
        public Q4 GyroToPointing {get{return qGP;}}
        public double RollRad {get{return roll;}}
        public OrbitalState LastState {get;private set;}
        public OrbitalTarget LastGoal {get;private set;}
        public double LastStepPositionResidualM {get;private set;}=double.NaN;
        public double LastStepVelocityResidualMS {get;private set;}=double.NaN;
        private static string F(double v){return v.ToString("G9",CultureInfo.InvariantCulture);}
        private static string Vec(V3 v){return "["+F(v.X)+" "+F(v.Y)+" "+F(v.Z)+"]";}
        public OrbitalAttitudeGuidance(IOrbitalStateSource stateSource,double startUT,Q4 initial,
            OrbitalPointing pointing,Q4 gyroToPointing,double rollRad,double minDuration,
            double maxDuration,double maxRate,double maxAccel,double posTolerance,double velTolerance)
        {
            if(stateSource==null||!NavMath.Finite(startUT)||!NavMath.Finite(minDuration)||
                !NavMath.Finite(maxDuration)||!NavMath.Finite(maxRate)||!NavMath.Finite(maxAccel)||
                !NavMath.Finite(posTolerance)||!NavMath.Finite(velTolerance)||
                !(minDuration>0&&maxDuration>=minDuration&&maxRate>0&&maxAccel>0&&posTolerance>0&&velTolerance>0))
                throw new ArgumentException("Invalid orbital capture constraints");
            source=stateSource;StartUT=startUT;Pointing=pointing;qGP=gyroToPointing.Unit();
            roll=rollRad;rateLimit=maxRate;accelLimit=maxAccel;
            positionTolerance=posTolerance;velocityTolerance=velTolerance;
            OrbitalState s=Read(startUT);
            OrbitalTarget goal=KSTOrbitFrame.Target(s,pointing,qGP,roll);
            phi=NavMath.Log(goal.Q.Inverse()*initial.Unit());
            // Leave margin for changing natural orbital frame rate. Budget
            // the cross term in the moving-frame acceleration exactly.
            // This is a local bound; every reference is checked online.
            double orbitW=Math.Sqrt(goal.Rate.Norm2)*1.25+.02*NavMath.RadPerDeg;
            double orbitA=Math.Sqrt(goal.Acceleration.Norm2)*1.25+.001*NavMath.RadPerDeg;
            double spareW=maxRate-orbitW;
            double spareA=maxAccel-orbitA-orbitW*Math.Max(0,spareW);
            if(!(spareW>0&&spareA>0))throw new ArgumentException("Orbital frame exceeds reserved guidance budget");
            Duration=Math.Max(minDuration,Math.Max(1.875*CaptureAngleRad/spareW,
                Math.Sqrt((10/Math.Sqrt(3))*CaptureAngleRad/spareA)));
            if(!NavMath.Finite(Duration)||Duration>maxDuration)throw new ArgumentException("Orbital capture duration exceeds limit");
            LastState=s;LastGoal=goal;
        }
        private OrbitalState Read(double ut)
        {
            OrbitalState s=source.Read(ut);s.Validate(ut);
            if(haveLast)
            {
                double dt=ut-last.UT;
                if(s.Body!=last.Body||s.Mu!=last.Mu)throw new ArgumentException("Orbital central body changed");
                if(dt< -1e-6||dt>.15)throw new ArgumentException("Orbital timing discontinuity");
                // Reject jumps in the catalog frame, including unhandled
                // world-frame/SOI changes. Relative states avoid origin shifts.
                V3 rp=last.R+last.V*dt+last.Gravity*(.5*dt*dt);
                V3 vp=last.V+last.Gravity*dt;
                LastStepPositionResidualM=Math.Sqrt((s.R-rp).Norm2);
                LastStepVelocityResidualMS=Math.Sqrt((s.V-vp).Norm2);
                if(!NavMath.Finite(LastStepPositionResidualM)||!NavMath.Finite(LastStepVelocityResidualMS)||
                    LastStepPositionResidualM>positionTolerance||LastStepVelocityResidualMS>velocityTolerance)
                    // Include the REJECTED state in the reason because the
                    // existing controller STOP CSV row carries no navigation.
                    throw new ArgumentException("Orbital state discontinuity / noncoast: dt="+F(dt)+
                        " s; dr="+F(LastStepPositionResidualM)+" m (limit "+F(positionTolerance)+
                        "); dv="+F(LastStepVelocityResidualMS)+" m/s (limit "+F(velocityTolerance)+
                        "); orbit-live r="+F(s.LivePositionDifferenceM)+" m; orbit-live v="+F(s.LiveVelocityDifferenceMS)+
                        " m/s; previous orbit-live r="+F(last.LivePositionDifferenceM)+" m; previous orbit-live v="+
                        F(last.LiveVelocityDifferenceMS)+" m/s; r_prev="+Vec(last.R)+"; v_prev="+Vec(last.V)+
                        "; r_rejected="+Vec(s.R)+"; v_rejected="+Vec(s.V));
            }
            last=s;haveLast=true;return s;
        }
        public AttitudeReference Evaluate(double ut)
        {
            if(!NavMath.Finite(ut)||ut<StartUT-1e-6)throw new ArgumentException("Orbital reference before start");
            OrbitalState state=Read(ut);
            OrbitalTarget goal=KSTOrbitFrame.Target(state,Pointing,qGP,roll);
            double u=Math.Max(0,Math.Min(1,(ut-StartUT)/Duration));
            double progress=u*u*u*(10+u*(-15+6*u));
            double kd=-30*u*u*(1-u)*(1-u)/Duration;
            double kdd=-60*u*(1-u)*(1-2*u)/(Duration*Duration);
            Q4 e=NavMath.Exp(phi*(1-progress));
            V3 transported=e.Inverse().Rotate(goal.Rate), relative=phi*kd;
            V3 rate=transported+relative;
            V3 acceleration=e.Inverse().Rotate(goal.Acceleration)-V3.Cross(relative,transported)+phi*kdd;
            Q4 q=(goal.Q*e).Unit();
            if(!NavMath.Finite(rate)||!NavMath.Finite(acceleration)||
                Math.Sqrt(rate.Norm2)>rateLimit*(1+1e-9)||
                Math.Sqrt(acceleration.Norm2)>accelLimit*(1+1e-9))
                throw new ArgumentException("Orbital guidance budget exceeded");
            LastState=state;LastGoal=goal;
            return new AttitudeReference(ut,q,rate,acceleration,Math.Max(0,Math.Min(1,progress)),u>=1);
        }
    }
}
