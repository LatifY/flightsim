using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;

namespace Flightsim.Viewer
{
    public static class PilotInput
    {
        public static PilotAxes Read()
        {
            float pitch = 0f;
            float roll = 0f;
            float yaw = 0f;
            float throttle = 0f;

            var keyboard = Keyboard.current;
            if (keyboard != null)
            {
                pitch += Axis(keyboard.wKey, keyboard.sKey);
                roll += Axis(keyboard.aKey, keyboard.dKey);
                yaw += Axis(keyboard.qKey, keyboard.eKey);
                throttle += Axis(keyboard.leftCtrlKey, keyboard.leftShiftKey);
            }

            var gamepad = Gamepad.current;
            if (gamepad != null)
            {
                var leftStick = gamepad.leftStick.ReadValue();
                pitch -= leftStick.y;
                roll += leftStick.x;
                yaw += gamepad.rightStick.ReadValue().x;
                throttle += gamepad.rightTrigger.ReadValue() - gamepad.leftTrigger.ReadValue();
            }

            return new PilotAxes(pitch, roll, yaw, throttle);
        }

        public static TrimInput ReadTrim()
        {
            float pitch = 0f;
            float roll = 0f;
            bool reset = false;

            var keyboard = Keyboard.current;
            if (keyboard != null)
            {
                pitch += Axis(keyboard.tKey, keyboard.gKey);
                roll += Axis(keyboard.zKey, keyboard.cKey);
                reset |= keyboard.xKey.wasPressedThisFrame;
            }

            var gamepad = Gamepad.current;
            if (gamepad != null)
            {
                pitch += Axis(gamepad.dpad.up, gamepad.dpad.down);
                roll += Axis(gamepad.dpad.left, gamepad.dpad.right);
                reset |= gamepad.leftStickButton.wasPressedThisFrame;
            }

            return new TrimInput(pitch, roll, reset);
        }

        public static AutopilotKeys ReadAutopilot()
        {
            AutopilotMode? mode = null;
            int altitude = 0;
            int course = 0;
            int airspeed = 0;

            var keyboard = Keyboard.current;
            if (keyboard != null)
            {
                mode = Pressed(keyboard.digit0Key, AutopilotMode.Off) ?? Pressed(keyboard.digit1Key, AutopilotMode.WingsLevel) ?? Pressed(keyboard.digit2Key, AutopilotMode.Hold);
                altitude = Steps(keyboard.downArrowKey, keyboard.upArrowKey);
                course = Steps(keyboard.leftArrowKey, keyboard.rightArrowKey);
                airspeed = Steps(keyboard.minusKey, keyboard.equalsKey);
            }

            var gamepad = Gamepad.current;
            if (gamepad != null)
            {
                mode ??= Pressed(gamepad.buttonEast, AutopilotMode.Off) ?? Pressed(gamepad.buttonWest, AutopilotMode.WingsLevel) ?? Pressed(gamepad.buttonNorth, AutopilotMode.Hold);
            }

            return new AutopilotKeys(mode, altitude, course, airspeed);
        }

        static AutopilotMode? Pressed(ButtonControl key, AutopilotMode mode)
        {
            return key.wasPressedThisFrame ? mode : (AutopilotMode?)null;
        }

        static int Steps(ButtonControl down, ButtonControl up)
        {
            return (up.wasPressedThisFrame ? 1 : 0) - (down.wasPressedThisFrame ? 1 : 0);
        }

        static float Axis(ButtonControl negative, ButtonControl positive)
        {
            return (positive.isPressed ? 1f : 0f) - (negative.isPressed ? 1f : 0f);
        }
    }
}
