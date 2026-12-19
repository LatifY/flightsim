using System;

namespace Flightsim.Viewer
{
    public sealed class PlaybackClock
    {
        public const double SnapThreshold = 0.25;
        public const double CorrectionRate = 2.0;

        readonly double delay;
        bool started;

        public PlaybackClock(double delay)
        {
            this.delay = delay;
        }

        public double Time { get; private set; }

        public void Advance(double deltaTime, double newestTime)
        {
            double target = newestTime - delay;
            double predicted = Time + deltaTime;
            if (!started || Math.Abs(target - predicted) > SnapThreshold)
            {
                Time = target;
                started = true;
                return;
            }

            double correction = Math.Min(1.0, CorrectionRate * deltaTime);
            Time = predicted + (target - predicted) * correction;
        }
    }
}
