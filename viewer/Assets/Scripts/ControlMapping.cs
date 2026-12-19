using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct PilotAxes
    {
        public readonly float Pitch;
        public readonly float Roll;
        public readonly float Yaw;
        public readonly float Throttle;

        public PilotAxes(float pitch, float roll, float yaw, float throttle)
        {
            Pitch = Mathf.Clamp(pitch, -1f, 1f);
            Roll = Mathf.Clamp(roll, -1f, 1f);
            Yaw = Mathf.Clamp(yaw, -1f, 1f);
            Throttle = Mathf.Clamp(throttle, -1f, 1f);
        }
    }

    public static class ControlMapping
    {
        public const float ThrottleRate = 0.5f;
        public const float RudderAuthority = 0.3f;

        public static ControlInputs ToStick(PilotAxes axes, float throttle)
        {
            return new ControlInputs(-axes.Pitch, axes.Roll, -axes.Yaw * RudderAuthority, Mathf.Clamp01(throttle));
        }

        public static float MoveThrottle(float throttle, float change, float deltaTime)
        {
            return Mathf.Clamp01(throttle + change * ThrottleRate * deltaTime);
        }

        public static PilotAxes Approach(PilotAxes current, PilotAxes target, float rate, float deltaTime)
        {
            float step = rate * deltaTime;
            return new PilotAxes(
                Mathf.MoveTowards(current.Pitch, target.Pitch, step),
                Mathf.MoveTowards(current.Roll, target.Roll, step),
                Mathf.MoveTowards(current.Yaw, target.Yaw, step),
                target.Throttle);
        }
    }
}
