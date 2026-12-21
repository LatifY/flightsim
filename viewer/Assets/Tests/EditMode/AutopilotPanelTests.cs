using NUnit.Framework;
using UnityEngine;

namespace Flightsim.Viewer.Tests
{
    public class AutopilotPanelTests
    {
        static readonly FlightCondition Cruise = new FlightCondition(103.4f, 47.6f * Mathf.Deg2Rad, 24.6f);

        static AutopilotKeys Mode(AutopilotMode mode)
        {
            return new AutopilotKeys(mode, 0, 0, 0);
        }

        [Test]
        public void HoldCapturesTheCurrentFlightRounded()
        {
            var panel = new AutopilotPanel();
            Assert.IsTrue(panel.Apply(Mode(AutopilotMode.Hold), Cruise));

            Assert.AreEqual(AutopilotMode.Hold, panel.Mode);
            Assert.AreEqual(100f, panel.TargetAltitude);
            Assert.AreEqual(48f, panel.TargetCourse * Mathf.Rad2Deg, 1e-3f);
            Assert.AreEqual(25f, panel.TargetAirspeed);
        }

        [Test]
        public void ArrowsMoveTheTargetsOnlyInHold()
        {
            var panel = new AutopilotPanel();
            Assert.IsFalse(panel.Apply(new AutopilotKeys(null, 1, 1, 1), Cruise));

            panel.Apply(Mode(AutopilotMode.Hold), Cruise);
            Assert.IsTrue(panel.Apply(new AutopilotKeys(null, 2, -1, 1), Cruise));

            Assert.AreEqual(120f, panel.TargetAltitude);
            Assert.AreEqual(33f, panel.TargetCourse * Mathf.Rad2Deg, 1e-3f);
            Assert.AreEqual(26f, panel.TargetAirspeed);
        }

        [Test]
        public void CourseWrapsAndLimitsHold()
        {
            var panel = new AutopilotPanel();
            panel.Apply(Mode(AutopilotMode.Hold), new FlightCondition(40f, 175f * Mathf.Deg2Rad, 34.6f));
            panel.Apply(new AutopilotKeys(null, -3, 1, 3), Cruise);

            Assert.AreEqual(-170f, panel.TargetCourse * Mathf.Rad2Deg, 1e-3f);
            Assert.AreEqual(AutopilotPanel.MinimumAltitude, panel.TargetAltitude);
            Assert.AreEqual(AutopilotPanel.MaximumAirspeed, panel.TargetAirspeed);
        }

        [Test]
        public void CommandCarriesTheModeAsAByte()
        {
            var panel = new AutopilotPanel();
            panel.Apply(Mode(AutopilotMode.WingsLevel), Cruise);

            Assert.AreEqual(1, panel.Command.Mode);
            Assert.IsFalse(panel.Apply(Mode(AutopilotMode.WingsLevel), Cruise));
        }
    }
}
