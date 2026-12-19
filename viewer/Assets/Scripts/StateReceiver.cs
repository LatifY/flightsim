using System;
using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using System.Threading;

namespace Flightsim.Viewer
{
    public sealed class StateReceiver : IDisposable
    {
        readonly UdpClient client;
        readonly Thread thread;
        readonly ConcurrentQueue<StatePacket> packets = new ConcurrentQueue<StatePacket>();
        volatile bool running = true;
        int rejected;

        public StateReceiver(int port)
        {
            client = new UdpClient(port);
            thread = new Thread(ReceiveLoop) { IsBackground = true, Name = "fsim state receiver" };
            thread.Start();
        }

        public int Rejected => Volatile.Read(ref rejected);

        public bool TryDequeue(out StatePacket packet)
        {
            return packets.TryDequeue(out packet);
        }

        public void Dispose()
        {
            running = false;
            client.Close();
            thread.Join(500);
        }

        void ReceiveLoop()
        {
            var remote = new IPEndPoint(IPAddress.Any, 0);
            while (running)
            {
                try
                {
                    byte[] datagram = client.Receive(ref remote);
                    Accept(datagram);
                }
                catch (SocketException)
                {
                }
                catch (ObjectDisposedException)
                {
                    return;
                }
            }
        }

        void Accept(byte[] datagram)
        {
            if (Protocol.TryDecodeState(datagram, out StatePacket packet))
            {
                packets.Enqueue(packet);
            }
            else
            {
                Interlocked.Increment(ref rejected);
            }
        }
    }
}
