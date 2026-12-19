namespace Flightsim.Viewer
{
    public sealed class PacketStats
    {
        bool hasSequence;
        uint lastSequence;

        public long Received { get; private set; }
        public long Lost { get; private set; }
        public long Reordered { get; private set; }

        public void Record(uint sequence)
        {
            ++Received;
            if (!hasSequence)
            {
                hasSequence = true;
                lastSequence = sequence;
                return;
            }

            if (sequence <= lastSequence)
            {
                ++Reordered;
                return;
            }

            Lost += sequence - lastSequence - 1;
            lastSequence = sequence;
        }
    }
}
