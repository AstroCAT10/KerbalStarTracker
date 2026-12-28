using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Read-only controller-epoch prediction. The caller first obtains a VALID
    // constant-rate ControlNavigation. No truth or persistent filter is used.
    public sealed class AccelerationPrediction
    {
        public Q4 Attitude;
        // Both expressed in gyro axes. EndRateCorrection recovers the
        // gyro interval endpoint; FutureRateCorrection extrapolates to control UT.
        public V3 EndRateCorrection,FutureRateCorrection,RotationCorrection;
        public V3 ControlRateCorrection {get{return EndRateCorrection+FutureRateCorrection;}}
        public double CorrectionArcsec,PeakAccelerationRadS2,PeakWheelAccelerationRadS2;
    }

    // A feedback-only selection; never writes to the shared navigation
    // snapshot or relaxes the existing attitude/covariance gate.
    public sealed class ControlRateSelection
    {
        public V3 Baseline,Candidate,Feedback;
        public bool HasCandidate,Applied;
        public string Status;
    }

    public static class ControlRateFeedback
    {
        // Return false only when the raw or actually selected feedback rate
        // exceeds the safety bound or is nonfinite. A missing model falls
        // back to the original mean gyro rate; never use a previous candidate.
        public static bool TrySelect(V3 raw,AccelerationPrediction prediction,bool enabled,
            bool compareOnly,bool attitudeApplied,double maximumRate,out ControlRateSelection result)
        {
            result=new ControlRateSelection{Baseline=raw,Feedback=raw,Status="DISABLED"};
            if(!NavMath.Finite(raw)||!NavMath.Finite(maximumRate)||!(maximumRate>0)||
                Math.Sqrt(raw.Norm2)>maximumRate)
            {result.Status="RAW_RATE_LIMIT";return false;}
            if(!enabled)return true;
            if(prediction==null)
            {result.Status="NO_VALID_MODEL";return true;}
            V3 correction=prediction.ControlRateCorrection;
            V3 candidate=raw+correction;
            if(!NavMath.Finite(correction)||!NavMath.Finite(candidate)||
                !NavMath.Finite(candidate.Norm2))
            {result.Status="NONFINITE_CANDIDATE";return true;}
            result.HasCandidate=true;result.Candidate=candidate;
            bool tooFast=Math.Sqrt(candidate.Norm2)>maximumRate;
            if(compareOnly)
            {result.Status=tooFast?"SHADOW_RATE_LIMIT":"VALID_SHADOW";return true;}
            // Keep the attitude and rate models consistent. If the existing
            // predictor fell back (e.g. invalid assisted covariance), the
            // rate cannot silently opt back into the rejected model.
            if(!attitudeApplied)
            {result.Status="ATTITUDE_NOT_APPLIED";return true;}
            if(tooFast)
            {result.Status="PREDICTED_RATE_LIMIT";return false;}
            result.Feedback=candidate;result.Applied=true;result.Status="VALID_ACTIVE";
            return true;
        }
    }

    public sealed class ControlAccelerationHistory
    {
        private struct Issue
        {
            public double UT;
            public V3 Acceleration;
            public Issue(double ut,V3 acceleration){UT=ut;Acceleration=acceleration;}
        }
        private readonly List<Issue> issues=new List<Issue>();
        private const double Eps=1e-8;
        private const double MaxGap=.05; // fallback for discontinuous physics callbacks
        public void Clear(){issues.Clear();}

        // Record ONLY after actually assigning the final float actuator commands.
        // Invalidate on a time discontinuity; retain enough history for both
        // gyro integration interval and control extrapolation.
        public void Record(double ut,V3 acceleration)
        {
            if(!NavMath.Finite(ut)||!NavMath.Finite(acceleration)){Clear();return;}
            if(issues.Count>0)
            {
                double dt=ut-issues[issues.Count-1].UT;
                if(dt< -Eps||dt>MaxGap)Clear();
                else if(Math.Abs(dt)<=Eps)
                {issues[issues.Count-1]=new Issue(ut,acceleration);return;}
            }
            issues.Add(new Issue(ut,acceleration));
            while(issues.Count>128||(issues.Count>1&&ut-issues[0].UT>.5))
                issues.RemoveAt(0);
        }

        // Signed alignment is effective command time minus logged issue UT.
        // Negative alignment is permitted for known callback/physics timestamp
        // conventions, NEVER for using commands issued at/after n.UT.
        // alpha(t) is zero-order held between known, aligned command epochs;
        // hold the last known acceleration through the prediction epoch.
        public bool TryPredict(ControlNavigation n,double alignmentSeconds,
            double scale,double maxAccelerationRadS2,out AccelerationPrediction result,out string reason)
        {
            return TryPredictWithDisturbance(n,alignmentSeconds,scale,maxAccelerationRadS2,
                maxAccelerationRadS2,new V3(),out result,out reason);
        }

        // Generalized predictor. The independently observed residual is
        // locally constant across the short gyro integration/extrapolation
        // horizon. Wheel commands retain their own aligned history.
        // The caller validates disturbance freshness, model agreement and
        // transition guards. No residual is ever recorded in wheel history.
        public bool TryPredictWithDisturbance(ControlNavigation n,double alignmentSeconds,
            double scale,double maxWheelAccelerationRadS2,double maxAccelerationRadS2,V3 disturbance,
            out AccelerationPrediction result,out string reason)
        {
            result=null;reason="BAD_MODEL_SETTINGS";
            if(n==null||!NavMath.Finite(alignmentSeconds)||Math.Abs(alignmentSeconds)>.06||
                !NavMath.Finite(scale)||scale<0||scale>1.5||
                !NavMath.Finite(maxWheelAccelerationRadS2)||maxWheelAccelerationRadS2<=0||
                !NavMath.Finite(maxAccelerationRadS2)||maxAccelerationRadS2<=0||
                !NavMath.Finite(disturbance))return false;
            double s=n.SampleStartUT,e=n.SampleUT,t=n.UT,T=e-s,h=t-e;
            reason="BAD_INTERVAL";
            if(!NavMath.Finite(s)||!NavMath.Finite(e)||!NavMath.Finite(t)||
                !(T>0&&T<=.1)||h< -Eps||h>.15||!NavMath.Finite(n.Rate))return false;
            reason="NO_EXTRAPOLATION";
            if(h<=Eps)return false;

            // Strictly causal in the ISSUE epoch even for negative alignment.
            int last=issues.Count-1;
            while(last>=0&&issues[last].UT>=t-Eps)last--;
            reason="NO_COMMAND_HISTORY";
            if(last<0)return false;
            reason="COMMAND_HISTORY_STALE";
            if(t-issues[last].UT>MaxGap+Eps)return false;
            // A positive offset can place recent known commands in the future:
            // only intervals whose aligned start precedes t contribute.
            int first=last;
            while(first>=0&&issues[first].UT+alignmentSeconds>s+Eps)first--;
            reason="COMMAND_HISTORY_WARMUP";
            if(first<0)return false;

            V3 endCorrection=new V3(),futureRate=new V3(),futureRotation=new V3();double peakAcceleration=0,peakWheelAcceleration=0;
            for(int j=first;j<=last;j++)
            {
                double l=issues[j].UT+alignmentSeconds;
                double r=j<last?issues[j+1].UT+alignmentSeconds:t;
                if(l>=t)break;
                if(j<last&&issues[j+1].UT-issues[j].UT>MaxGap+Eps)
                {reason="COMMAND_HISTORY_GAP";return false;}
                V3 wheel=issues[j].Acceleration*scale;
                // Check wheel AND net independently. Cancellation must not
                // mask invalid wheel history or excessive net acceleration.
                if(!NavMath.Finite(wheel)||Math.Sqrt(wheel.Norm2)>maxWheelAccelerationRadS2)
                {reason="ACCELERATION_BOUND";return false;}
                V3 a=wheel+disturbance;
                if(!NavMath.Finite(a)||Math.Sqrt(a.Norm2)>maxAccelerationRadS2)
                {reason="NET_ACCELERATION_BOUND";return false;}
                if(Math.Min(r,t)>Math.Max(l,s))
                {
                    peakAcceleration=Math.Max(peakAcceleration,Math.Sqrt(a.Norm2));
                    peakWheelAcceleration=Math.Max(peakWheelAcceleration,Math.Sqrt(wheel.Norm2));
                }
                // Recover rate at gyro interval END from its measured mean:
                // integral_s^e ((tau-s)/T)*alpha(tau) d tau.
                double lo=Math.Max(l,s),hi=Math.Min(r,e);
                if(hi>lo)
                    endCorrection=endCorrection+a*((hi-lo)*(hi+lo-2*s)/(2*T));
                // Additional rotation during extrapolation:
                // integral_e^t (t-tau)*alpha(tau) d tau.
                lo=Math.Max(l,e);hi=Math.Min(r,t);
                if(hi>lo)
                {
                    // Integral of the same causal acceleration over [e,t].
                    // This recovers instantaneous feedback rate at controller UT.
                    futureRate=futureRate+a*(hi-lo);
                    futureRotation=futureRotation+a*((hi-lo)*(2*t-hi-lo)/2);
                }
            }
            V3 correction=endCorrection*h+futureRotation;
            V3 rateCorrection=endCorrection+futureRate;
            if(!NavMath.Finite(correction)||!NavMath.Finite(endCorrection)||!NavMath.Finite(futureRate)||
                !NavMath.Finite(rateCorrection)||!NavMath.Finite(n.Rate+rateCorrection)||
                Math.Sqrt(rateCorrection.Norm2)>maxAccelerationRadS2*(.5*T+h)+1e-9||
                Math.Sqrt(correction.Norm2)>maxAccelerationRadS2*h*(T+h)*.5+1e-9)
            {reason="CORRECTION_BOUND";return false;}
            // Short-interval body-rate integral; one exponential, accurate to
            // first order in noncommuting increments. Same right convention
            // as the MEKF. Never mutate n or the persistent filter here.
            try
            {
                Q4 q=(n.SampleAttitude*NavMath.Exp(n.Rate*h+correction)).Unit();
                result=new AccelerationPrediction{Attitude=q,EndRateCorrection=endCorrection,
                    FutureRateCorrection=futureRate,RotationCorrection=correction,PeakAccelerationRadS2=peakAcceleration,PeakWheelAccelerationRadS2=peakWheelAcceleration,CorrectionArcsec=Q4.DistanceDeg(n.Attitude,q)*3600};
                if(!NavMath.Finite(result.CorrectionArcsec))
                {result=null;reason="NONFINITE_PREDICTION";return false;}
                reason="VALID";return true;
            }
            catch(ArgumentException){reason="BAD_QUATERNION";return false;}
        }
    }
}
