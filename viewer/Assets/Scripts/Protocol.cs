using System;
using System.Buffers.Binary;
using UnityEngine;

namespace Flightsim.Viewer
{
    public static class Protocol
    {
        public const ushort Magic = 0x4653;
        public const byte Version = 2;
        public const int HeaderSize = 16;
        public const int AutopilotBlockSize = 16;
        public const int StatePacketSize = HeaderSize + 20 * 4 + AutopilotBlockSize;
        public const int InputPacketSize = 32;
        public const int AutopilotPacketSize = HeaderSize + AutopilotBlockSize;

        const byte StateType = 1;
        const byte InputType = 2;
        const byte AutopilotType = 3;
        const int AutopilotPadding = 3;

        public static bool TryDecodeState(ReadOnlySpan<byte> bytes, out StatePacket packet)
        {
            packet = default;
            if (bytes.Length != StatePacketSize || !TryReadHeader(bytes, StateType, out uint sequence, out double simTime))
            {
                return false;
            }

            var reader = new FloatReader(bytes.Slice(HeaderSize));
            packet = new StatePacket
            {
                Sequence = sequence,
                SimTime = simTime,
                PositionNed = new NedVector(reader.Next(), reader.Next(), reader.Next()),
                Attitude = new NedAttitude(reader.Next(), reader.Next(), reader.Next(), reader.Next()),
                VelocityBody = new Vector3(reader.Next(), reader.Next(), reader.Next()),
                AngularVelocityBody = new Vector3(reader.Next(), reader.Next(), reader.Next()),
                Airspeed = reader.Next(),
                Alpha = reader.Next(),
                Beta = reader.Next(),
                Controls = new ControlInputs(reader.Next(), reader.Next(), reader.Next(), reader.Next()),
                Autopilot = reader.NextAutopilot(),
            };
            return true;
        }

        public static byte[] EncodeInput(uint sequence, double simTime, ControlInputs controls)
        {
            var bytes = new byte[InputPacketSize];
            var span = bytes.AsSpan();
            WriteHeader(span, InputType, sequence, simTime);
            WriteFloat(span, HeaderSize, controls.Elevator);
            WriteFloat(span, HeaderSize + 4, controls.Aileron);
            WriteFloat(span, HeaderSize + 8, controls.Rudder);
            WriteFloat(span, HeaderSize + 12, controls.Throttle);
            return bytes;
        }

        public static byte[] EncodeAutopilot(uint sequence, double simTime, AutopilotStatus status)
        {
            var bytes = new byte[AutopilotPacketSize];
            var span = bytes.AsSpan();
            WriteHeader(span, AutopilotType, sequence, simTime);
            span[HeaderSize] = status.Mode;
            int floats = HeaderSize + 1 + AutopilotPadding;
            WriteFloat(span, floats, status.TargetAltitude);
            WriteFloat(span, floats + 4, status.TargetCourse);
            WriteFloat(span, floats + 8, status.TargetAirspeed);
            return bytes;
        }

        static bool TryReadHeader(ReadOnlySpan<byte> bytes, byte expectedType, out uint sequence, out double simTime)
        {
            sequence = BinaryPrimitives.ReadUInt32LittleEndian(bytes.Slice(4));
            simTime = BitConverter.Int64BitsToDouble(BinaryPrimitives.ReadInt64LittleEndian(bytes.Slice(8)));
            return BinaryPrimitives.ReadUInt16LittleEndian(bytes) == Magic && bytes[2] == Version && bytes[3] == expectedType;
        }

        static void WriteHeader(Span<byte> bytes, byte type, uint sequence, double simTime)
        {
            BinaryPrimitives.WriteUInt16LittleEndian(bytes, Magic);
            bytes[2] = Version;
            bytes[3] = type;
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.Slice(4), sequence);
            BinaryPrimitives.WriteInt64LittleEndian(bytes.Slice(8), BitConverter.DoubleToInt64Bits(simTime));
        }

        static void WriteFloat(Span<byte> bytes, int offset, float value)
        {
            BinaryPrimitives.WriteInt32LittleEndian(bytes.Slice(offset), BitConverter.SingleToInt32Bits(value));
        }

        ref struct FloatReader
        {
            ReadOnlySpan<byte> remaining;

            public FloatReader(ReadOnlySpan<byte> bytes)
            {
                remaining = bytes;
            }

            public float Next()
            {
                float value = BitConverter.Int32BitsToSingle(BinaryPrimitives.ReadInt32LittleEndian(remaining));
                remaining = remaining.Slice(4);
                return value;
            }

            public AutopilotStatus NextAutopilot()
            {
                byte mode = remaining[0];
                remaining = remaining.Slice(1 + AutopilotPadding);
                return new AutopilotStatus(mode, Next(), Next(), Next());
            }
        }
    }
}
