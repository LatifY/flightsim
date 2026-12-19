using NUnit.Framework;
using UnityEngine;

namespace Flightsim.Viewer.Tests
{
    public class SnapshotBufferTests
    {
        static Snapshot At(double time, Vector3 position, Quaternion rotation)
        {
            return new Snapshot(time, position, rotation, default);
        }

        static Snapshot At(double time, float x)
        {
            return At(time, new Vector3(x, 0f, 0f), Quaternion.identity);
        }

        [Test]
        public void InterpolatesPositionAndRotationBetweenSnapshots()
        {
            var buffer = new SnapshotBuffer(8);
            buffer.Add(At(1.0, Vector3.zero, Quaternion.identity));
            buffer.Add(At(2.0, new Vector3(10f, 0f, 0f), Quaternion.Euler(0f, 90f, 0f)));

            Snapshot middle = buffer.Sample(1.5);

            Assert.AreEqual(5f, middle.Position.x, 1e-5f);
            Assert.AreEqual(45f, middle.Rotation.eulerAngles.y, 1e-3f);
        }

        [Test]
        public void ClampsOutsideTheBufferedRange()
        {
            var buffer = new SnapshotBuffer(8);
            buffer.Add(At(1.0, 1f));
            buffer.Add(At(2.0, 2f));

            Assert.AreEqual(1f, buffer.Sample(0.0).Position.x);
            Assert.AreEqual(2f, buffer.Sample(5.0).Position.x);
        }

        [Test]
        public void IgnoresLateAndDuplicateSnapshots()
        {
            var buffer = new SnapshotBuffer(8);
            buffer.Add(At(1.0, 1f));
            buffer.Add(At(2.0, 2f));

            Assert.IsFalse(buffer.Add(At(2.0, 9f)));
            Assert.IsFalse(buffer.Add(At(1.5, 9f)));
            Assert.AreEqual(2, buffer.Count);
        }

        [Test]
        public void StartsOverWhenTheServerRestarts()
        {
            var buffer = new SnapshotBuffer(8);
            buffer.Add(At(30.0, 1f));
            buffer.Add(At(31.0, 2f));

            Assert.IsTrue(buffer.Add(At(0.0, 3f)));
            Assert.AreEqual(1, buffer.Count);
            Assert.AreEqual(0.0, buffer.NewestTime);
        }

        [Test]
        public void DropsOldestBeyondCapacity()
        {
            var buffer = new SnapshotBuffer(3);
            for (int i = 0; i < 5; ++i)
            {
                buffer.Add(At(i, i));
            }

            Assert.AreEqual(3, buffer.Count);
            Assert.AreEqual(2f, buffer.Sample(0.0).Position.x);
        }

        [Test]
        public void JumpsInsteadOfSweepingAcrossATeleport()
        {
            var buffer = new SnapshotBuffer(8);
            buffer.Add(At(1.0, 0f));
            buffer.Add(At(2.0, 500f));

            Assert.AreEqual(500f, buffer.Sample(1.1).Position.x);
        }
    }
}
