using System;

namespace KerbalStarTracker.Core
{
    // Pure policy for driven hand-eye calibration. No sensor, game, or Unity state.
    // One complete 12-interval excitation pattern has balanced held-out axes;
    // the two signed held-out sets are balanced over 24 intervals.
    public sealed class HandEyeCheckpointPlan
    {
        public readonly bool Adaptive;
        public readonly int First,Maximum;
        public const int Step=12;
        public HandEyeCheckpointPlan(bool adaptive,int first,int maximum,int fixedCount,
            int minimumTraining,int minimumValidation)
        {
            Adaptive=adaptive;
            First=adaptive?first:fixedCount;
            Maximum=adaptive?maximum:fixedCount;
            if (First < (adaptive ? 12 : 16) || Maximum < First || Maximum > 64 ||
                First % 4 != 0 || Maximum % 4 != 0 ||
                (adaptive && (First % Step != 0 || Maximum % Step != 0)) ||
                First - First / 4 < minimumTraining || First / 4 < minimumValidation)
                throw new ArgumentException("Invalid hand-eye checkpoint counts");
        }
        public int Next(int completed)
        {
            if(completed<First)return First;
            if(completed>=Maximum)return Maximum;
            // Strictly greater than count; incomplete partial blocks are
            // rounded up to the next checkpoint, capped at Maximum.
            return Math.Min(Maximum,First+((completed-First)/Step+1)*Step);
        }
        public bool IsCheckpoint(int completed)
        {
            if(completed>=Maximum)return true;
            return Adaptive&&completed>=First&&(completed-First)%Step==0;
        }
        public bool CanExtend(int completed,string status)
        {
            // Only a plausible data-quality/geometry shortfall can trigger
            // more maneuvering. Fail closed on numerical/configuration errors.
            if(!Adaptive||completed>=Maximum||!IsCheckpoint(completed))return false;
            switch(status)
            {
                case "MOUNT_UNCERTAINTY_TOO_LARGE":
                case "RESIDUAL_LIMIT_EXCEEDED":
                case "INSUFFICIENT_MULTIAXIS_MOTION":
                case "VALIDATION_NEEDS_DIFFERENT_AXES":
                    return true;
                default:return false;
            }
        }
    }
}
