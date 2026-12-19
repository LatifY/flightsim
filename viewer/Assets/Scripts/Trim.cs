using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct TrimInput
    {
        public readonly float Pitch;
        public readonly float Roll;
        public readonly bool Reset;

        public TrimInput(float pitch, float roll, bool reset)
        {
            Pitch = Mathf.Clamp(pitch, -1f, 1f);
            Roll = Mathf.Clamp(roll, -1f, 1f);
            Reset = reset;
        }
    }

    public readonly struct Trim
    {
        public const float Rate = 0.2f;
        public const float Limit = 0.5f;

        public readonly float Pitch;
        public readonly float Roll;

        public Trim(float pitch, float roll)
        {
            Pitch = Mathf.Clamp(pitch, -Limit, Limit);
            Roll = Mathf.Clamp(roll, -Limit, Limit);
        }

        public Trim Move(TrimInput input, float deltaTime)
        {
            if (input.Reset)
            {
                return default;
            }
            return new Trim(Pitch + input.Pitch * Rate * deltaTime, Roll + input.Roll * Rate * deltaTime);
        }

        public PilotAxes Apply(PilotAxes stick)
        {
            return new PilotAxes(stick.Pitch + Pitch, stick.Roll + Roll, stick.Yaw, stick.Throttle);
        }
    }
}
