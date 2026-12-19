using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct EulerAngles
    {
        public readonly float Roll;
        public readonly float Pitch;
        public readonly float Yaw;

        public EulerAngles(float roll, float pitch, float yaw)
        {
            Roll = roll;
            Pitch = pitch;
            Yaw = yaw;
        }
    }

    public static class Frames
    {
        public static Vector3 ToUnity(NedVector ned)
        {
            return new Vector3(ned.East, -ned.Down, ned.North);
        }

        public static Vector3 BodyToUnity(Vector3 frd)
        {
            return new Vector3(frd.y, -frd.z, frd.x);
        }

        public static Quaternion ToUnity(NedAttitude q)
        {
            return new Quaternion(-q.Y, q.Z, -q.X, q.W);
        }

        public static float Altitude(NedVector ned)
        {
            return -ned.Down;
        }

        public static EulerAngles ToEulerAngles(NedAttitude q)
        {
            float roll = Mathf.Atan2(2f * (q.W * q.X + q.Y * q.Z), 1f - 2f * (q.X * q.X + q.Y * q.Y));
            float pitch = Mathf.Asin(Mathf.Clamp(2f * (q.W * q.Y - q.Z * q.X), -1f, 1f));
            float yaw = Mathf.Atan2(2f * (q.W * q.Z + q.X * q.Y), 1f - 2f * (q.Y * q.Y + q.Z * q.Z));
            return new EulerAngles(roll, pitch, yaw);
        }

        public static float HeadingDegrees(float yaw)
        {
            float degrees = yaw * Mathf.Rad2Deg;
            return degrees < 0f ? degrees + 360f : degrees;
        }
    }
}
