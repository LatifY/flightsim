using UnityEngine;

namespace Flightsim.Viewer
{
    public enum AutopilotMode : byte
    {
        Off = 0,
        WingsLevel = 1,
        Hold = 2,
    }

    public readonly struct AutopilotKeys
    {
        public readonly AutopilotMode? Mode;
        public readonly int AltitudeSteps;
        public readonly int CourseSteps;
        public readonly int AirspeedSteps;

        public AutopilotKeys(AutopilotMode? mode, int altitudeSteps, int courseSteps, int airspeedSteps)
        {
            Mode = mode;
            AltitudeSteps = altitudeSteps;
            CourseSteps = courseSteps;
            AirspeedSteps = airspeedSteps;
        }
    }

    public readonly struct FlightCondition
    {
        public readonly float Altitude;
        public readonly float Course;
        public readonly float Airspeed;

        public FlightCondition(float altitude, float course, float airspeed)
        {
            Altitude = altitude;
            Course = course;
            Airspeed = airspeed;
        }
    }

    public sealed class AutopilotPanel
    {
        public const float AltitudeStep = 10f;
        public const float CourseStepDegrees = 15f;
        public const float AirspeedStep = 1f;
        public const float MinimumAirspeed = 18f;
        public const float MaximumAirspeed = 35f;
        public const float MinimumAltitude = 30f;

        public AutopilotMode Mode { get; private set; } = AutopilotMode.Off;
        public float TargetAltitude { get; private set; }
        public float TargetCourse { get; private set; }
        public float TargetAirspeed { get; private set; }

        public AutopilotStatus Command => new AutopilotStatus((byte)Mode, TargetAltitude, TargetCourse, TargetAirspeed);

        public bool Apply(AutopilotKeys keys, FlightCondition current)
        {
            bool changed = false;
            if (keys.Mode.HasValue && keys.Mode.Value != Mode)
            {
                if (keys.Mode.Value == AutopilotMode.Hold)
                {
                    Capture(current);
                }
                Mode = keys.Mode.Value;
                changed = true;
            }
            if (Mode == AutopilotMode.Hold && (keys.AltitudeSteps != 0 || keys.CourseSteps != 0 || keys.AirspeedSteps != 0))
            {
                TargetAltitude = Mathf.Max(MinimumAltitude, TargetAltitude + keys.AltitudeSteps * AltitudeStep);
                TargetCourse = WrapCourse(TargetCourse + keys.CourseSteps * CourseStepDegrees * Mathf.Deg2Rad);
                TargetAirspeed = Mathf.Clamp(TargetAirspeed + keys.AirspeedSteps * AirspeedStep, MinimumAirspeed, MaximumAirspeed);
                changed = true;
            }
            return changed;
        }

        void Capture(FlightCondition current)
        {
            TargetAltitude = Mathf.Max(MinimumAltitude, Mathf.Round(current.Altitude / AltitudeStep) * AltitudeStep);
            float courseDegrees = Mathf.Round(current.Course * Mathf.Rad2Deg);
            TargetCourse = WrapCourse(courseDegrees * Mathf.Deg2Rad);
            TargetAirspeed = Mathf.Clamp(Mathf.Round(current.Airspeed), MinimumAirspeed, MaximumAirspeed);
        }

        public static float WrapCourse(float course)
        {
            return course - 2f * Mathf.PI * Mathf.Floor((course + Mathf.PI) / (2f * Mathf.PI));
        }
    }
}
