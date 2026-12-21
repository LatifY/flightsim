using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct HudReadout
    {
        public readonly bool HasState;
        public readonly string Link;
        public readonly float Airspeed;
        public readonly float Altitude;
        public readonly float Heading;
        public readonly float PitchDegrees;
        public readonly float RollDegrees;
        public readonly float AlphaDegrees;
        public readonly ControlInputs Controls;
        public readonly Trim Trim;
        public readonly AutopilotStatus Autopilot;

        HudReadout(bool hasState, string link, float airspeed, float altitude, float heading, float pitchDegrees, float rollDegrees, float alphaDegrees, ControlInputs controls, Trim trim, AutopilotStatus autopilot)
        {
            HasState = hasState;
            Link = link;
            Airspeed = airspeed;
            Altitude = altitude;
            Heading = heading;
            PitchDegrees = pitchDegrees;
            RollDegrees = rollDegrees;
            AlphaDegrees = alphaDegrees;
            Controls = controls;
            Trim = trim;
            Autopilot = autopilot;
        }

        public static HudReadout Waiting(string link)
        {
            return new HudReadout(false, link, 0f, 0f, 0f, 0f, 0f, 0f, default, default, default);
        }

        public static HudReadout From(StatePacket packet, string link, Trim trim)
        {
            EulerAngles angles = Frames.ToEulerAngles(packet.Attitude);
            return new HudReadout(true, link, packet.Airspeed, Frames.Altitude(packet.PositionNed), Frames.HeadingDegrees(angles.Yaw),
                                  angles.Pitch * Mathf.Rad2Deg, angles.Roll * Mathf.Rad2Deg, packet.Alpha * Mathf.Rad2Deg, packet.Controls, trim, packet.Autopilot);
        }
    }
}
