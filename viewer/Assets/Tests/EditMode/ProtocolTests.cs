using System;
using System.Buffers.Binary;
using NUnit.Framework;

namespace Flightsim.Viewer.Tests
{
    public class ProtocolTests
    {
        static byte[] StateBytes(uint sequence, double simTime, Func<int, float> value)
        {
            var bytes = new byte[Protocol.StatePacketSize];
            BinaryPrimitives.WriteUInt16LittleEndian(bytes, Protocol.Magic);
            bytes[2] = Protocol.Version;
            bytes[3] = 1;
            BinaryPrimitives.WriteUInt32LittleEndian(bytes.AsSpan(4), sequence);
            BinaryPrimitives.WriteInt64LittleEndian(bytes.AsSpan(8), BitConverter.DoubleToInt64Bits(simTime));
            for (int i = 0; i < 20; ++i)
            {
                BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(Protocol.HeaderSize + 4 * i), BitConverter.SingleToInt32Bits(value(i)));
            }
            bytes[96] = 2;
            for (int i = 0; i < 3; ++i)
            {
                BinaryPrimitives.WriteInt32LittleEndian(bytes.AsSpan(100 + 4 * i), BitConverter.SingleToInt32Bits(value(20 + i)));
            }
            return bytes;
        }

        [Test]
        public void DecodesEveryStateFieldInOrder()
        {
            byte[] bytes = StateBytes(7, 1.25, i => i + 1);

            Assert.IsTrue(Protocol.TryDecodeState(bytes, out StatePacket packet));

            Assert.AreEqual(7u, packet.Sequence);
            Assert.AreEqual(1.25, packet.SimTime);
            Assert.AreEqual(1f, packet.PositionNed.North);
            Assert.AreEqual(3f, packet.PositionNed.Down);
            Assert.AreEqual(4f, packet.Attitude.W);
            Assert.AreEqual(7f, packet.Attitude.Z);
            Assert.AreEqual(8f, packet.VelocityBody.x);
            Assert.AreEqual(13f, packet.AngularVelocityBody.z);
            Assert.AreEqual(14f, packet.Airspeed);
            Assert.AreEqual(16f, packet.Beta);
            Assert.AreEqual(17f, packet.Controls.Elevator);
            Assert.AreEqual(20f, packet.Controls.Throttle);
            Assert.AreEqual(2, packet.Autopilot.Mode);
            Assert.AreEqual(21f, packet.Autopilot.TargetAltitude);
            Assert.AreEqual(23f, packet.Autopilot.TargetAirspeed);
        }

        [Test]
        public void EncodesAutopilotCommandBytes()
        {
            byte[] bytes = Protocol.EncodeAutopilot(5, 0.0, new AutopilotStatus(2, 120f, 0f, 25f));

            Assert.AreEqual(Protocol.AutopilotPacketSize, bytes.Length);
            Assert.AreEqual(new byte[] { 0x53, 0x46, 0x02, 0x03 }, bytes[0..4]);
            Assert.AreEqual(new byte[] { 0x02, 0x00, 0x00, 0x00 }, bytes[16..20]);
            Assert.AreEqual(new byte[] { 0x00, 0x00, 0xF0, 0x42 }, bytes[20..24]);
        }

        [Test]
        public void ReadsSequenceAndTimeAsLittleEndian()
        {
            byte[] bytes = StateBytes(0x01020304, 1.0, i => 0f);

            Assert.AreEqual(new byte[] { 0x04, 0x03, 0x02, 0x01 }, bytes[4..8]);
            Assert.AreEqual(new byte[] { 0xF0, 0x3F }, bytes[14..16]);
            Assert.IsTrue(Protocol.TryDecodeState(bytes, out StatePacket packet));
            Assert.AreEqual(0x01020304u, packet.Sequence);
            Assert.AreEqual(1.0, packet.SimTime);
        }

        [Test]
        public void RejectsMalformedStatePackets()
        {
            byte[] wrongMagic = StateBytes(1, 0.0, i => 0f);
            wrongMagic[0] ^= 0xFF;
            byte[] wrongVersion = StateBytes(1, 0.0, i => 0f);
            wrongVersion[2] = 9;
            byte[] wrongType = StateBytes(1, 0.0, i => 0f);
            wrongType[3] = 2;

            Assert.IsFalse(Protocol.TryDecodeState(wrongMagic, out _));
            Assert.IsFalse(Protocol.TryDecodeState(wrongVersion, out _));
            Assert.IsFalse(Protocol.TryDecodeState(wrongType, out _));
            Assert.IsFalse(Protocol.TryDecodeState(new byte[Protocol.StatePacketSize - 1], out _));
        }

        [Test]
        public void EncodesInputPacketBytes()
        {
            byte[] bytes = Protocol.EncodeInput(0x01020304, 1.0, new ControlInputs(1f, 0f, -2f, 0.5f));

            Assert.AreEqual(Protocol.InputPacketSize, bytes.Length);
            Assert.AreEqual(new byte[] { 0x53, 0x46, 0x02, 0x02 }, bytes[0..4]);
            Assert.AreEqual(new byte[] { 0x04, 0x03, 0x02, 0x01 }, bytes[4..8]);
            Assert.AreEqual(new byte[] { 0x00, 0x00, 0x80, 0x3F }, bytes[16..20]);
            Assert.AreEqual(new byte[] { 0x00, 0x00, 0x00, 0xC0 }, bytes[24..28]);
            Assert.AreEqual(new byte[] { 0x00, 0x00, 0x00, 0x3F }, bytes[28..32]);
        }
    }
}
