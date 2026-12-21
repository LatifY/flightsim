using UnityEngine;

namespace Flightsim.Viewer
{
    public sealed class FlightHud : MonoBehaviour
    {
        const float ReferenceHeight = 1080f;
        const float PixelsPerDegree = 10f;
        const float LadderStep = 10f;
        const float LadderRange = 25f;
        const string Help = "W/S A/D Q/E fly   Shift/Ctrl throttle   T/G Z/C X trim   0/1/2 autopilot off/level/hold   arrows -/= targets";

        static readonly Color HudColor = new Color(0.35f, 1f, 0.45f, 0.95f);
        static readonly Color ShadowColor = new Color(0f, 0f, 0f, 0.55f);

        HudReadout readout = HudReadout.Waiting("");
        GUIStyle label;
        GUIStyle centered;
        float scale;

        public void Show(HudReadout newReadout)
        {
            readout = newReadout;
        }

        void OnGUI()
        {
            scale = Screen.height / ReferenceHeight;
            EnsureStyles();
            DrawText(new Rect(24f * scale, 20f * scale, 900f * scale, 40f * scale), readout.Link, label);
            DrawText(new Rect(24f * scale, Screen.height - 50f * scale, 1800f * scale, 40f * scale), Help, label);
            if (!readout.HasState)
            {
                return;
            }

            var center = new Vector2(Screen.width * 0.5f, Screen.height * 0.45f);
            DrawPitchLadder(center);
            DrawAircraftSymbol(center);
            DrawTapes(center);
            DrawControls();
        }

        void EnsureStyles()
        {
            int fontSize = Mathf.Max(12, Mathf.RoundToInt(22f * scale));
            if (label != null && label.fontSize == fontSize)
            {
                return;
            }

            label = new GUIStyle(GUI.skin.label) { fontSize = fontSize, fontStyle = FontStyle.Bold, alignment = TextAnchor.MiddleLeft };
            centered = new GUIStyle(label) { alignment = TextAnchor.MiddleCenter };
        }

        void DrawPitchLadder(Vector2 center)
        {
            Matrix4x4 saved = GUI.matrix;
            GUIUtility.RotateAroundPivot(-readout.RollDegrees, center);
            float pitch = readout.PitchDegrees;
            float first = Mathf.Ceil((pitch - LadderRange) / LadderStep) * LadderStep;
            for (float angle = first; angle <= pitch + LadderRange; angle += LadderStep)
            {
                float y = center.y + (pitch - angle) * PixelsPerDegree * scale;
                bool horizon = Mathf.Approximately(angle, 0f);
                float halfWidth = (horizon ? 260f : 110f) * scale;
                float gap = 60f * scale;
                DrawBar(center.x - gap - halfWidth, y, halfWidth);
                DrawBar(center.x + gap, y, halfWidth);
                if (!horizon)
                {
                    string text = Mathf.RoundToInt(angle).ToString();
                    DrawText(new Rect(center.x + gap + halfWidth + 8f * scale, y - 16f * scale, 60f * scale, 32f * scale), text, label);
                }
            }
            GUI.matrix = saved;
        }

        void DrawAircraftSymbol(Vector2 center)
        {
            float wing = 40f * scale;
            float gap = 14f * scale;
            DrawBar(center.x - gap - wing, center.y, wing);
            DrawBar(center.x + gap, center.y, wing);
            DrawRect(new Rect(center.x - 3f * scale, center.y - 3f * scale, 6f * scale, 6f * scale));
        }

        void DrawTapes(Vector2 center)
        {
            float boxWidth = 170f * scale;
            float boxHeight = 44f * scale;
            float offset = 420f * scale;
            DrawText(new Rect(center.x - offset - boxWidth, center.y - boxHeight * 0.5f, boxWidth, boxHeight), $"SPD {readout.Airspeed:0.0}", centered);
            DrawText(new Rect(center.x + offset, center.y - boxHeight * 0.5f, boxWidth, boxHeight), $"ALT {readout.Altitude:0}", centered);
            DrawText(new Rect(center.x - boxWidth * 0.5f, 60f * scale, boxWidth, boxHeight), $"HDG {readout.Heading:000}", centered);
            DrawText(new Rect(center.x - 400f * scale, 100f * scale, 800f * scale, boxHeight), AutopilotText(readout.Autopilot), centered);
        }

        static string AutopilotText(AutopilotStatus status)
        {
            switch ((AutopilotMode)status.Mode)
            {
                case AutopilotMode.WingsLevel:
                    return "AP WINGS LEVEL";
                case AutopilotMode.Hold:
                    float course = Frames.HeadingDegrees(status.TargetCourse);
                    return $"AP HOLD   ALT {status.TargetAltitude:0}   CRS {course:000}   SPD {status.TargetAirspeed:0}";
                default:
                    return "AP OFF";
            }
        }

        void DrawControls()
        {
            ControlInputs controls = readout.Controls;
            string text = $"α {readout.AlphaDegrees:0.0}°   THR {controls.Throttle * 100f:0}%   " +
                          $"δe {controls.Elevator * Mathf.Rad2Deg:0.0}°   δa {controls.Aileron * Mathf.Rad2Deg:0.0}°   δr {controls.Rudder * Mathf.Rad2Deg:0.0}°   " +
                          $"TRIM pitch {readout.Trim.Pitch * 100f:+0;-0;0}%  roll {readout.Trim.Roll * 100f:+0;-0;0}%";
            DrawText(new Rect(24f * scale, Screen.height - 90f * scale, 1200f * scale, 40f * scale), text, label);
        }

        void DrawBar(float x, float y, float width)
        {
            float thickness = Mathf.Max(2f, 3f * scale);
            DrawRect(new Rect(x, y - thickness * 0.5f, width, thickness));
        }

        static void DrawRect(Rect rect)
        {
            GUI.color = ShadowColor;
            GUI.DrawTexture(new Rect(rect.x + 1f, rect.y + 1f, rect.width, rect.height), Texture2D.whiteTexture);
            GUI.color = HudColor;
            GUI.DrawTexture(rect, Texture2D.whiteTexture);
        }

        static void DrawText(Rect rect, string text, GUIStyle style)
        {
            GUI.color = ShadowColor;
            GUI.Label(new Rect(rect.x + 2f, rect.y + 2f, rect.width, rect.height), text, style);
            GUI.color = HudColor;
            GUI.Label(rect, text, style);
        }
    }
}
