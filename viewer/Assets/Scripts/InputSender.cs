using System;
using System.Net;
using System.Net.Sockets;

namespace Flightsim.Viewer
{
    public sealed class InputSender : IDisposable
    {
        readonly UdpClient client = new UdpClient();
        readonly IPEndPoint server;
        uint sequence;

        public InputSender(string host, int port)
        {
            server = new IPEndPoint(IPAddress.Parse(host), port);
        }

        public long Failures { get; private set; }

        public void Send(ControlInputs controls, double simTime)
        {
            byte[] packet = Protocol.EncodeInput(sequence++, simTime, controls);
            try
            {
                client.Send(packet, packet.Length, server);
            }
            catch (SocketException)
            {
                ++Failures;
            }
        }

        public void Dispose()
        {
            client.Close();
        }
    }
}
