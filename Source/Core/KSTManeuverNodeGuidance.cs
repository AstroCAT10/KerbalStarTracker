using System;

namespace KerbalStarTracker.Core
{
    // DeltaV components are the stock node coordinates; BurnGalaxy is the
    // full planned velocity change in the catalog inertial frame (m/s).
    public struct ManeuverNodeState
    {
        public readonly double UT, NodeUT;
        public readonly V3 DeltaV, BurnGalaxy;
        public readonly string Body;
        public ManeuverNodeState(double ut,double nodeUT,V3 deltaV,V3 burnGalaxy,string body)
        {UT=ut;NodeUT=nodeUT;DeltaV=deltaV;BurnGalaxy=burnGalaxy;Body=body;}
        public double Magnitude {get{return Math.Sqrt(BurnGalaxy.Norm2);}}
    }

    // The adapter is responsible for binding the SAME selected node and
    // rejecting replacement, reordering, or a change in orbital primary.
    public interface IManeuverNodeSource { ManeuverNodeState Read(double ut); }

    public sealed class ManeuverNodeGuidance : IAttitudeGuidance
    {
        private readonly IManeuverNodeSource source;
        private readonly QuinticAttitudeSlew slew;
        private readonly double minDV,editTime,editDV,driftAngle,driftMagnitude,driftFraction;
        public string Kind {get{return "MANEUVER_NODE";}}
        public double StartUT {get{return slew.StartUT;}}
        public double Duration {get{return slew.Duration;}}
        public double PeakRate {get{return slew.PeakRate;}}
        public double PeakAcceleration {get{return slew.PeakAcceleration;}}
        public Q4 Goal {get{return slew.Goal;}}
        public Q4 GyroToPointing {get;private set;}
        public double RollRad {get;private set;}
        public ManeuverNodeState Planned {get;private set;}
        public ManeuverNodeState LastState {get;private set;}
        // Planned remains the original stock node and is used for edit checks.
        // CommandedBurnGalaxy may instead be the corrected finite-burn plan.
        public V3 CommandedBurnGalaxy {get;private set;}
        public V3 Nose {get{return CommandedBurnGalaxy.Unit();}}
        public double LastDirectionDriftDeg {get;private set;}
        public double LastMagnitudeDriftMS {get;private set;}

        // Active rotations: G->I, G->P, P->I=G->I * inverse(G->P).
        // P +Z is the thrust/pointing nose; +Y is the roll datum.
        // The shortest swing aligns the estimated current nose with delta-v,
        // leaving roll free. A signed offset twists about the FINAL nose.
        public static Q4 Target(Q4 initial,Q4 gyroToPointing,V3 burnGalaxy,double rollRad)
        {
            if(!NavMath.Finite(rollRad)||Math.Abs(rollRad)>Math.PI+1e-12)
                throw new ArgumentException("Invalid node roll offset");
            Q4 mount=gyroToPointing.Unit();
            Q4 p0=(initial.Unit()*mount.Inverse()).Unit();
            // Work in the initial pointing frame: crossing an exact +Z
            // with the local goal avoids loss of perpendicularity when the
            // two inertial vectors are nearly antiparallel.
            V3 local=p0.Inverse().Rotate(burnGalaxy.Unit()).Unit();
            V3 cross=new V3(-local.Y,local.X,0);
            double sn=Math.Sqrt(cross.Norm2),cs=Math.Max(-1,Math.Min(1,local.Z));
            Q4 swing=new Q4(1,0,0,0);
            if(sn>1e-12)swing=NavMath.Exp(cross*(Math.Atan2(sn,cs)/sn));
            else if(cs<0)swing=NavMath.Exp(new V3(0,Math.PI,0));
            return (p0*swing*NavMath.Exp(new V3(0,0,rollRad))*mount).Unit();
        }

        public ManeuverNodeGuidance(IManeuverNodeSource source,double startUT,Q4 initial,Q4 gyroToPointing,
            double rollRad,double minDuration,double maxDuration,double rateLimit,double accelerationLimit,
            double readyLead,double minDeltaV,double editTimeTolerance,double editDVTolerance,
            double driftAngleDeg,double driftMagnitudeMS,double driftRelativeFraction,V3? commandedBurnGalaxy=null)
        {
            if(source==null||!NavMath.Finite(startUT)||!(minDuration>0&&maxDuration>=minDuration&&maxDuration<=1200&&
                readyLead>=0&&readyLead<=600&&minDeltaV>0&&minDeltaV<=100&&
                editTimeTolerance>=0&&editTimeTolerance<=1&&editDVTolerance>=0&&editDVTolerance<=1&&
                driftAngleDeg>0&&driftAngleDeg<=5&&driftMagnitudeMS>=0&&driftMagnitudeMS<=10&&
                driftRelativeFraction>=0&&driftRelativeFraction<=.05))
                throw new ArgumentException("Invalid maneuver guidance settings");
            this.source=source;minDV=minDeltaV;editTime=editTimeTolerance;editDV=editDVTolerance;
            driftAngle=driftAngleDeg;driftMagnitude=driftMagnitudeMS;driftFraction=driftRelativeFraction;
            GyroToPointing=gyroToPointing.Unit();RollRad=rollRad;
            Planned=source.Read(startUT);ValidateSample(Planned,startUT);
            LastState=Planned;
            CommandedBurnGalaxy=commandedBurnGalaxy??Planned.BurnGalaxy;
            if(!NavMath.Finite(CommandedBurnGalaxy)||!NavMath.Finite(CommandedBurnGalaxy.Norm2)||
                Math.Sqrt(CommandedBurnGalaxy.Norm2)<minDeltaV||
                V3.AngleDeg(CommandedBurnGalaxy,Planned.BurnGalaxy)>10)
                throw new ArgumentException("Invalid corrected finite-burn pointing target");
            slew=new QuinticAttitudeSlew(startUT,initial,Target(initial,GyroToPointing,CommandedBurnGalaxy,rollRad),
                minDuration,rateLimit,accelerationLimit);
            if(Duration>maxDuration)throw new ArgumentException("Node capture exceeds maximum slew duration");
            if(Planned.NodeUT-startUT<=Duration+readyLead)
                throw new ArgumentException(string.Format(System.Globalization.CultureInfo.InvariantCulture,
                    "Insufficient node lead: need more than {0:F1} s (capture {1:F1} s + margin {2:F1} s)",
                    Duration+readyLead,Duration,readyLead));
        }

        private void ValidateSample(ManeuverNodeState s,double ut)
        {
            if(!NavMath.Finite(s.UT)||!NavMath.Finite(ut)||Math.Abs(s.UT-ut)>1e-6||
                !NavMath.Finite(s.NodeUT)||!NavMath.Finite(s.DeltaV)||!NavMath.Finite(s.BurnGalaxy)||
                !NavMath.Finite(s.Magnitude)||s.Magnitude<minDV||string.IsNullOrEmpty(s.Body))
                throw new ArgumentException("Missing/invalid maneuver node or negligible delta-v");
            if(s.NodeUT<=ut)throw new ArgumentException("Maneuver node epoch reached (coast-only guidance)");
        }

        public AttitudeReference Evaluate(double ut)
        {
            if(!NavMath.Finite(ut)||ut<StartUT-1e-6)throw new ArgumentException("Invalid maneuver reference epoch");
            if(ut>=Planned.NodeUT)throw new ArgumentException("Maneuver node epoch reached (coast-only guidance)");
            ManeuverNodeState s=source.Read(ut);
            ValidateSample(s,ut);
            if(s.Body!=Planned.Body||Math.Abs(s.NodeUT-Planned.NodeUT)>editTime||
                Math.Sqrt((s.DeltaV-Planned.DeltaV).Norm2)>editDV)
                throw new ArgumentException("Maneuver node edited; preview and engage again");
            double a=V3.AngleDeg(s.BurnGalaxy,Planned.BurnGalaxy);
            double dm=Math.Abs(s.Magnitude-Planned.Magnitude);
            if(!NavMath.Finite(a)||!NavMath.Finite(dm)||a>driftAngle||
                dm>Math.Max(driftMagnitude,driftFraction*Planned.Magnitude))
                throw new ArgumentException("Maneuver burn vector changed; preview and engage again");
            LastState=s;LastDirectionDriftDeg=a;LastMagnitudeDriftMS=dm;
            return slew.Evaluate(ut);
        }

        public double NoseErrorDeg(Q4 attitude)
        {return V3.AngleDeg(attitude.Unit().Rotate(GyroToPointing.Inverse().Rotate(new V3(0,0,1))),Nose);}
    }
}
