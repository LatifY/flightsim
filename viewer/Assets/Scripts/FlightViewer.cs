using System;
using System.Net.Sockets;
using UnityEngine;

namespace Flightsim.Viewer
{
    public sealed class FlightViewer : MonoBehaviour
    {
        const int SnapshotCapacity = 64;
        const double LinkTimeout = 1.0;
        const double AutopilotCommandPeriod = 0.1;

        [SerializeField] int statePort = 47800;
        [SerializeField] string serverHost = "127.0.0.1";
        [SerializeField] int inputPort = 47801;
        [SerializeField] float interpolationDelay = 0.1f;
        [SerializeField] float inputRate = 60f;
        [SerializeField] float stickResponse = 3f;

        readonly SnapshotBuffer snapshots = new SnapshotBuffer(SnapshotCapacity);
        readonly PacketStats stats = new PacketStats();
        PlaybackClock clock;
        StateReceiver receiver;
        InputSender sender;
        AircraftVisual aircraft;
        ChaseCamera chaseCamera;
        FlightHud hud;
        string networkError;
        PilotAxes stick;
        Trim trim;
        readonly AutopilotPanel autopilot = new AutopilotPanel();
        double nextAutopilotTime;
        float throttle;
        bool hasThrottle;
        double nextInputTime;
        double lastPacketTime = double.NegativeInfinity;
        double rateWindowStart;
        long rateWindowReceived;
        float packetRate;
        float frameRate;

        void Awake()
        {
            Application.runInBackground = true;
            clock = new PlaybackClock(interpolationDelay);
            aircraft = AircraftModel.Build();
            Camera camera = Camera.main != null ? Camera.main : new GameObject("Main Camera").AddComponent<Camera>();
            chaseCamera = camera.gameObject.AddComponent<ChaseCamera>();
            chaseCamera.Follow(aircraft.Root);
            World.Configure(camera, aircraft.Root);
            hud = gameObject.AddComponent<FlightHud>();
            OpenNetwork();
        }

        void OpenNetwork()
        {
            try
            {
                receiver = new StateReceiver(statePort);
                sender = new InputSender(serverHost, inputPort);
            }
            catch (SocketException exception)
            {
                networkError = $"cannot open udp {statePort}: {exception.Message}";
            }
        }

        void Update()
        {
            double now = Time.unscaledTimeAsDouble;
            UpdateFrameRate();
            DrainPackets(now);
            UpdatePacketRate(now);
            if (snapshots.Count == 0)
            {
                hud.Show(HudReadout.Waiting(networkError ?? $"waiting for fsim_server on udp {statePort}"));
                return;
            }

            clock.Advance(Time.unscaledDeltaTime, snapshots.NewestTime);
            Snapshot view = snapshots.Sample(clock.Time);
            aircraft.Root.SetPositionAndRotation(view.Position, view.Rotation);
            chaseCamera.TrackVelocity(view.Rotation * Frames.BodyToUnity(view.Packet.VelocityBody));
            aircraft.Animate(view.Packet.Controls, Time.unscaledDeltaTime);
            SendPilotInput(now);
            SendAutopilot(now, view);
            hud.Show(HudReadout.From(view.Packet, LinkText(now), trim));
        }

        void OnDestroy()
        {
            receiver?.Dispose();
            sender?.Dispose();
        }

        void DrainPackets(double now)
        {
            if (receiver == null)
            {
                return;
            }

            while (receiver.TryDequeue(out StatePacket packet))
            {
                stats.Record(packet.Sequence);
                snapshots.Add(Snapshot.From(packet));
                lastPacketTime = now;
                if (!hasThrottle)
                {
                    throttle = packet.Controls.Throttle;
                    hasThrottle = true;
                }
            }
        }

        void UpdatePacketRate(double now)
        {
            double elapsed = now - rateWindowStart;
            if (elapsed < 1.0)
            {
                return;
            }

            packetRate = (float)((stats.Received - rateWindowReceived) / elapsed);
            rateWindowStart = now;
            rateWindowReceived = stats.Received;
        }

        void UpdateFrameRate()
        {
            float deltaTime = Time.unscaledDeltaTime;
            if (deltaTime > 0f)
            {
                frameRate = Mathf.Lerp(frameRate, 1f / deltaTime, 0.05f);
            }
        }

        void SendPilotInput(double now)
        {
            float deltaTime = Time.unscaledDeltaTime;
            PilotAxes target = PilotInput.Read();
            stick = ControlMapping.Approach(stick, target, stickResponse, deltaTime);
            trim = trim.Move(PilotInput.ReadTrim(), deltaTime);
            throttle = ControlMapping.MoveThrottle(throttle, target.Throttle, deltaTime);
            if (now < nextInputTime)
            {
                return;
            }

            nextInputTime = Math.Max(nextInputTime + 1.0 / inputRate, now);
            sender.Send(ControlMapping.ToStick(trim.Apply(stick), throttle), clock.Time);
        }

        void SendAutopilot(double now, Snapshot view)
        {
            Vector3 velocity = view.Rotation * Frames.BodyToUnity(view.Packet.VelocityBody);
            var current = new FlightCondition(Frames.Altitude(view.Packet.PositionNed), Mathf.Atan2(velocity.x, velocity.z), view.Packet.Airspeed);
            bool changed = autopilot.Apply(PilotInput.ReadAutopilot(), current);
            if (!changed && now < nextAutopilotTime)
            {
                return;
            }

            nextAutopilotTime = now + AutopilotCommandPeriod;
            sender.SendAutopilot(autopilot.Command, clock.Time);
        }

        string LinkText(double now)
        {
            if (now - lastPacketTime > LinkTimeout)
            {
                return $"LINK LOST   last packet {now - lastPacketTime:0.0} s ago";
            }
            return $"FPS {frameRate:0}   LINK {packetRate:0} Hz   received {stats.Received}   lost {stats.Lost}   reordered {stats.Reordered}   rejected {receiver.Rejected}";
        }
    }
}
