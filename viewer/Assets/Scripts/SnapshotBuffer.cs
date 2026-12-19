using System.Collections.Generic;
using UnityEngine;

namespace Flightsim.Viewer
{
    public readonly struct Snapshot
    {
        public readonly double Time;
        public readonly Vector3 Position;
        public readonly Quaternion Rotation;
        public readonly StatePacket Packet;

        public Snapshot(double time, Vector3 position, Quaternion rotation, StatePacket packet)
        {
            Time = time;
            Position = position;
            Rotation = rotation;
            Packet = packet;
        }

        public static Snapshot From(StatePacket packet)
        {
            return new Snapshot(packet.SimTime, Frames.ToUnity(packet.PositionNed), Frames.ToUnity(packet.Attitude), packet);
        }
    }

    public sealed class SnapshotBuffer
    {
        public const double RestartTolerance = 1.0;
        public const float TeleportDistance = 50f;

        readonly List<Snapshot> snapshots = new List<Snapshot>();
        readonly int capacity;

        public SnapshotBuffer(int capacity)
        {
            this.capacity = capacity;
        }

        public int Count => snapshots.Count;
        public double NewestTime => snapshots[snapshots.Count - 1].Time;

        public bool Add(Snapshot snapshot)
        {
            if (snapshots.Count > 0 && snapshot.Time <= NewestTime)
            {
                if (snapshot.Time > NewestTime - RestartTolerance)
                {
                    return false;
                }
                snapshots.Clear();
            }

            snapshots.Add(snapshot);
            if (snapshots.Count > capacity)
            {
                snapshots.RemoveAt(0);
            }
            return true;
        }

        public Snapshot Sample(double time)
        {
            if (time <= snapshots[0].Time)
            {
                return snapshots[0];
            }
            if (time >= NewestTime)
            {
                return snapshots[snapshots.Count - 1];
            }

            int later = FirstLaterThan(time);
            return Blend(snapshots[later - 1], snapshots[later], time);
        }

        int FirstLaterThan(double time)
        {
            int index = 1;
            while (snapshots[index].Time <= time)
            {
                ++index;
            }
            return index;
        }

        static Snapshot Blend(Snapshot earlier, Snapshot later, double time)
        {
            if (Vector3.Distance(earlier.Position, later.Position) > TeleportDistance)
            {
                return later;
            }

            float t = (float)((time - earlier.Time) / (later.Time - earlier.Time));
            return new Snapshot(time, Vector3.Lerp(earlier.Position, later.Position, t), Quaternion.Slerp(earlier.Rotation, later.Rotation, t), earlier.Packet);
        }
    }
}
