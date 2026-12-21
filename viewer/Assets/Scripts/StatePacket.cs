using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct NedVector
    {
        public readonly float North;
        public readonly float East;
        public readonly float Down;

        public NedVector(float north, float east, float down)
        {
            North = north;
            East = east;
            Down = down;
        }
    }

    public readonly struct NedAttitude
    {
        public readonly float W;
        public readonly float X;
        public readonly float Y;
        public readonly float Z;

        public NedAttitude(float w, float x, float y, float z)
        {
            W = w;
            X = x;
            Y = y;
            Z = z;
        }
    }

    public readonly struct ControlInputs
    {
        public readonly float Elevator;
        public readonly float Aileron;
        public readonly float Rudder;
        public readonly float Throttle;

        public ControlInputs(float elevator, float aileron, float rudder, float throttle)
        {
            Elevator = elevator;
            Aileron = aileron;
            Rudder = rudder;
            Throttle = throttle;
        }
    }

    public struct AutopilotStatus
    {
        public byte Mode;
        public float TargetAltitude;
        public float TargetCourse;
        public float TargetAirspeed;

        public AutopilotStatus(byte mode, float targetAltitude, float targetCourse, float targetAirspeed)
        {
            Mode = mode;
            TargetAltitude = targetAltitude;
            TargetCourse = targetCourse;
            TargetAirspeed = targetAirspeed;
        }
    }

    public struct StatePacket
    {
        public uint Sequence;
        public double SimTime;
        public NedVector PositionNed;
        public NedAttitude Attitude;
        public Vector3 VelocityBody;
        public Vector3 AngularVelocityBody;
        public float Airspeed;
        public float Alpha;
        public float Beta;
        public ControlInputs Controls;
        public AutopilotStatus Autopilot;
    }
}
