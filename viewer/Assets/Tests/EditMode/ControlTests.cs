using NUnit.Framework;

namespace Flightsim.Viewer.Tests
{
    public class ControlTests
    {
        [Test]
        public void StickSignsMatchTheAerodynamicConvention()
        {
            ControlInputs pullRightRightPedal = ControlMapping.ToStick(new PilotAxes(1f, 1f, 1f, 0f), 0.7f);

            Assert.AreEqual(-1f, pullRightRightPedal.Elevator);
            Assert.AreEqual(1f, pullRightRightPedal.Aileron);
            Assert.AreEqual(-ControlMapping.RudderAuthority, pullRightRightPedal.Rudder);
            Assert.AreEqual(0.7f, pullRightRightPedal.Throttle);
        }

        [Test]
        public void ThrottleMovesAtItsRateAndStaysInRange()
        {
            Assert.AreEqual(0.75f, ControlMapping.MoveThrottle(0.5f, 1f, 0.5f), 1e-6f);
            Assert.AreEqual(1f, ControlMapping.MoveThrottle(0.9f, 1f, 1f));
            Assert.AreEqual(0f, ControlMapping.MoveThrottle(0.1f, -1f, 1f));
        }

        [Test]
        public void StickApproachesTargetAtLimitedRate()
        {
            var target = new PilotAxes(1f, -1f, 0f, 0f);
            PilotAxes moved = ControlMapping.Approach(default, target, 3f, 0.1f);

            Assert.AreEqual(0.3f, moved.Pitch, 1e-6f);
            Assert.AreEqual(-0.3f, moved.Roll, 1e-6f);
        }

        [Test]
        public void TrimAccumulatesClampsAndResets()
        {
            var trim = new Trim();
            trim = trim.Move(new TrimInput(1f, -1f, false), 1f);
            Assert.AreEqual(Trim.Rate, trim.Pitch, 1e-6f);
            Assert.AreEqual(-Trim.Rate, trim.Roll, 1e-6f);

            trim = trim.Move(new TrimInput(1f, 0f, false), 10f);
            Assert.AreEqual(Trim.Limit, trim.Pitch, 1e-6f);

            trim = trim.Move(new TrimInput(0f, 0f, true), 0.1f);
            Assert.AreEqual(0f, trim.Pitch);
            Assert.AreEqual(0f, trim.Roll);
        }

        [Test]
        public void TrimShiftsTheStickNeutral()
        {
            var trim = new Trim(0.2f, -0.1f);
            PilotAxes trimmed = trim.Apply(new PilotAxes(0.9f, 0f, 0.5f, 0.3f));

            Assert.AreEqual(1f, trimmed.Pitch);
            Assert.AreEqual(-0.1f, trimmed.Roll, 1e-6f);
            Assert.AreEqual(0.5f, trimmed.Yaw);
        }
    }
}
