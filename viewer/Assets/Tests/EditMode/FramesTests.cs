using NUnit.Framework;
using UnityEngine;

namespace Flightsim.Viewer.Tests
{
    public class FramesTests
    {
        const float Tolerance = 1e-5f;

        static NedAttitude AxisAngle(Vector3 axisNed, float degrees)
        {
            Vector3 axis = axisNed.normalized;
            float half = 0.5f * degrees * Mathf.Deg2Rad;
            float s = Mathf.Sin(half);
            return new NedAttitude(Mathf.Cos(half), axis.x * s, axis.y * s, axis.z * s);
        }

        static Vector3 RotateNed(NedAttitude q, Vector3 v)
        {
            var u = new Vector3(q.X, q.Y, q.Z);
            Vector3 t = 2f * Vector3.Cross(u, v);
            return v + q.W * t + Vector3.Cross(u, t);
        }

        static Vector3 NedToUnity(Vector3 ned)
        {
            return Frames.ToUnity(new NedVector(ned.x, ned.y, ned.z));
        }

        static void AssertClose(Vector3 expected, Vector3 actual)
        {
            Assert.AreEqual(expected.x, actual.x, Tolerance);
            Assert.AreEqual(expected.y, actual.y, Tolerance);
            Assert.AreEqual(expected.z, actual.z, Tolerance);
        }

        [Test]
        public void MapsNedPositionToUnityAxes()
        {
            AssertClose(new Vector3(2f, 100f, 1f), Frames.ToUnity(new NedVector(1f, 2f, -100f)));
        }

        [Test]
        public void MapsBodyAxesToUnityLocalAxes()
        {
            AssertClose(Vector3.forward, Frames.BodyToUnity(new Vector3(1f, 0f, 0f)));
            AssertClose(Vector3.right, Frames.BodyToUnity(new Vector3(0f, 1f, 0f)));
            AssertClose(Vector3.up, Frames.BodyToUnity(new Vector3(0f, 0f, -1f)));
        }

        [Test]
        public void YawEastPointsNoseAlongUnityX()
        {
            Quaternion rotation = Frames.ToUnity(AxisAngle(new Vector3(0f, 0f, 1f), 90f));
            AssertClose(Vector3.right, rotation * Vector3.forward);
        }

        [Test]
        public void PitchUpRaisesNose()
        {
            Quaternion rotation = Frames.ToUnity(AxisAngle(new Vector3(0f, 1f, 0f), 10f));
            Vector3 nose = rotation * Vector3.forward;
            Assert.AreEqual(Mathf.Sin(10f * Mathf.Deg2Rad), nose.y, Tolerance);
        }

        [Test]
        public void RollRightLowersRightWing()
        {
            Quaternion rotation = Frames.ToUnity(AxisAngle(new Vector3(1f, 0f, 0f), 30f));
            Vector3 rightWing = rotation * Vector3.right;
            Assert.Less(rightWing.y, -0.49f);
        }

        [Test]
        public void ConvertedRotationMatchesNedRotationForAnyAxis()
        {
            NedAttitude q = AxisAngle(new Vector3(0.3f, -0.8f, 0.5f), 71f);
            Quaternion rotation = Frames.ToUnity(q);
            var body = new Vector3(0.4f, -1.2f, 2.5f);

            Vector3 expected = NedToUnity(RotateNed(q, body));
            Vector3 actual = rotation * Frames.BodyToUnity(body);

            AssertClose(expected, actual);
        }

        [Test]
        public void ExtractsEulerAnglesFromNedAttitude()
        {
            NedAttitude q = AxisAngle(new Vector3(0f, 0f, 1f), -45f);
            EulerAngles angles = Frames.ToEulerAngles(q);

            Assert.AreEqual(0f, angles.Roll, Tolerance);
            Assert.AreEqual(0f, angles.Pitch, Tolerance);
            Assert.AreEqual(315f, Frames.HeadingDegrees(angles.Yaw), 1e-3f);
        }
    }
}
