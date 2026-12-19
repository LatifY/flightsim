using UnityEngine;

namespace Flightsim.Viewer
{
    public static class ControlSurfaces
    {
        public static Quaternion Elevator(float elevator)
        {
            return Quaternion.AngleAxis(-elevator * Mathf.Rad2Deg, Vector3.right);
        }

        public static Quaternion RightAileron(float aileron)
        {
            return Quaternion.AngleAxis(aileron * Mathf.Rad2Deg, Vector3.right);
        }

        public static Quaternion LeftAileron(float aileron)
        {
            return Quaternion.AngleAxis(-aileron * Mathf.Rad2Deg, Vector3.right);
        }

        public static Quaternion Rudder(float rudder)
        {
            return Quaternion.AngleAxis(rudder * Mathf.Rad2Deg, Vector3.up);
        }
    }
}
