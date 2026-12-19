using NUnit.Framework;

namespace Flightsim.Viewer.Tests
{
    public class PlaybackTests
    {
        [Test]
        public void ClockStartsOneDelayBehindNewestSnapshot()
        {
            var clock = new PlaybackClock(0.1);
            clock.Advance(0.016, 5.0);
            Assert.AreEqual(4.9, clock.Time, 1e-9);
        }

        [Test]
        public void ClockStaysNearTheDelayWhileFramesAndPacketsDisagree()
        {
            var clock = new PlaybackClock(0.1);
            double newest = 0.0;
            for (int frame = 0; frame < 600; ++frame)
            {
                double now = frame * 0.007;
                newest = System.Math.Floor(now * 60.0) / 60.0;
                clock.Advance(0.007, newest);
            }

            Assert.AreEqual(newest - 0.1, clock.Time, 0.02);
        }

        [Test]
        public void ClockSnapsAfterALargeJump()
        {
            var clock = new PlaybackClock(0.1);
            clock.Advance(0.016, 1.0);
            clock.Advance(0.016, 10.0);
            Assert.AreEqual(9.9, clock.Time, 1e-9);
        }

        [Test]
        public void StatsCountGapsAsLossAndOldSequencesAsReordered()
        {
            var stats = new PacketStats();
            foreach (uint sequence in new uint[] { 10, 11, 14, 13, 15 })
            {
                stats.Record(sequence);
            }

            Assert.AreEqual(5L, stats.Received);
            Assert.AreEqual(2L, stats.Lost);
            Assert.AreEqual(1L, stats.Reordered);
        }
    }
}
