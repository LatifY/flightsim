using NUnit.Framework;
using UnityEngine;

namespace Flightsim.Viewer.Tests
{
    public class ControlSurfaceTests
    {
        static readonly Vector3 TrailingEdge = new Vector3(0f, 0f, -1f);

        [Test]
        public void PositiveElevatorMovesTrailingEdgeDown()
        {
            Assert.Less((ControlSurfaces.Elevator(0.2f) * TrailingEdge).y, -0.1f);
        }

        [Test]
        public void PositiveAileronRaisesRightAndLowersLeft()
        {
            Assert.Greater((ControlSurfaces.RightAileron(0.2f) * TrailingEdge).y, 0.1f);
            Assert.Less((ControlSurfaces.LeftAileron(0.2f) * TrailingEdge).y, -0.1f);
        }

        [Test]
        public void PositiveRudderMovesTrailingEdgeLeft()
        {
            Assert.Less((ControlSurfaces.Rudder(0.2f) * TrailingEdge).x, -0.1f);
        }
    }
}
