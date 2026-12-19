using UnityEngine;

namespace Flightsim.Viewer
{
    public sealed class ChaseCamera : MonoBehaviour
    {
        public const float Distance = 9f;
        public const float Height = 2.5f;
        public const float LookAhead = 6f;
        public const float PositionDamping = 8f;
        public const float PathDamping = 3f;
        public const float SnapDistance = 100f;
        public const float MinimumSpeed = 1f;

        Transform target;
        Vector3 flightPath = Vector3.forward;

        public void Follow(Transform newTarget)
        {
            target = newTarget;
        }

        public void TrackVelocity(Vector3 velocity)
        {
            if (velocity.magnitude < MinimumSpeed)
            {
                return;
            }
            flightPath = Vector3.Slerp(flightPath, velocity.normalized, 1f - Mathf.Exp(-PathDamping * Time.deltaTime));
        }

        void LateUpdate()
        {
            if (target == null)
            {
                return;
            }

            Vector3 desired = target.position - flightPath * Distance + Vector3.up * Height;
            transform.position = Vector3.Distance(transform.position, desired) > SnapDistance
                                     ? desired
                                     : Vector3.Lerp(transform.position, desired, 1f - Mathf.Exp(-PositionDamping * Time.deltaTime));
            transform.rotation = Quaternion.LookRotation(target.position + flightPath * LookAhead - transform.position, Vector3.up);
        }
    }
}
