using UnityEngine;

namespace Flightsim.Viewer
{
    public sealed class AircraftVisual
    {
        public const float PropellerDegreesPerSecond = 2400f;

        readonly Transform propeller;
        readonly Transform elevator;
        readonly Transform leftAileron;
        readonly Transform rightAileron;
        readonly Transform rudder;

        public AircraftVisual(Transform root, Transform propeller, Transform elevator, Transform leftAileron, Transform rightAileron, Transform rudder)
        {
            Root = root;
            this.propeller = propeller;
            this.elevator = elevator;
            this.leftAileron = leftAileron;
            this.rightAileron = rightAileron;
            this.rudder = rudder;
        }

        public Transform Root { get; }

        public void Animate(ControlInputs controls, float deltaTime)
        {
            propeller.Rotate(0f, 0f, controls.Throttle * PropellerDegreesPerSecond * deltaTime, Space.Self);
            elevator.localRotation = ControlSurfaces.Elevator(controls.Elevator);
            leftAileron.localRotation = ControlSurfaces.LeftAileron(controls.Aileron);
            rightAileron.localRotation = ControlSurfaces.RightAileron(controls.Aileron);
            rudder.localRotation = ControlSurfaces.Rudder(controls.Rudder);
        }
    }

    public static class AircraftModel
    {
        const float DihedralDegrees = 3f;
        const float HalfSpan = 1.45f;
        const float WingChord = 0.15f;
        const float SurfaceChord = 0.06f;

        public static AircraftVisual Build()
        {
            var body = Shapes.Lit(new Color(0.9f, 0.91f, 0.93f), 0.65f);
            var accent = Shapes.Lit(new Color(0.95f, 0.42f, 0.1f), 0.55f);
            var dark = Shapes.Lit(new Color(0.08f, 0.09f, 0.1f), 0.8f, 0.3f);
            var surface = Shapes.Lit(new Color(0.78f, 0.8f, 0.83f), 0.5f);

            var root = new GameObject("Aircraft").transform;
            Shapes.Primitive(PrimitiveType.Capsule, root, "Fuselage", Vector3.zero, Quaternion.Euler(90f, 0f, 0f), new Vector3(0.24f, 0.85f, 0.24f), body);
            Shapes.Primitive(PrimitiveType.Sphere, root, "Spinner", new Vector3(0f, 0f, 0.86f), Quaternion.identity, new Vector3(0.1f, 0.1f, 0.14f), accent);
            Shapes.Primitive(PrimitiveType.Sphere, root, "SensorBall", new Vector3(0f, -0.12f, 0.42f), Quaternion.identity, Vector3.one * 0.11f, dark);
            Shapes.Box(root, "WingMount", new Vector3(0f, 0.1f, 0.12f), new Vector3(0.12f, 0.06f, 0.22f), body);
            Transform propeller = Shapes.Pivot(root, "Propeller", new Vector3(0f, 0f, 0.93f), Quaternion.identity);
            Shapes.Box(propeller, "Blade", Vector3.zero, new Vector3(0.05f, 0.6f, 0.015f), dark);

            Transform leftAileron = BuildWingHalf(root, -1f, body, accent, surface, Shapes.Glowing(new Color(1f, 0.1f, 0.08f)));
            Transform rightAileron = BuildWingHalf(root, 1f, body, accent, surface, Shapes.Glowing(new Color(0.1f, 1f, 0.25f)));

            Transform stabilizer = Shapes.Pivot(root, "Stabilizer", new Vector3(0f, 0.02f, -0.72f), Quaternion.identity);
            Shapes.Box(stabilizer, "StabilizerPanel", Vector3.zero, new Vector3(0.9f, 0.025f, 0.12f), body);
            Transform elevator = Shapes.Pivot(stabilizer, "Elevator", new Vector3(0f, 0f, -0.06f), Quaternion.identity);
            Shapes.Box(elevator, "ElevatorPanel", new Vector3(0f, 0f, -SurfaceChord * 0.5f), new Vector3(0.9f, 0.02f, SurfaceChord), surface);

            Transform fin = Shapes.Pivot(root, "Fin", new Vector3(0f, 0.18f, -0.73f), Quaternion.identity);
            Shapes.Box(fin, "FinPanel", Vector3.zero, new Vector3(0.025f, 0.3f, 0.13f), accent);
            Transform rudder = Shapes.Pivot(fin, "Rudder", new Vector3(0f, 0f, -0.065f), Quaternion.identity);
            Shapes.Box(rudder, "RudderPanel", new Vector3(0f, 0f, -SurfaceChord * 0.5f), new Vector3(0.02f, 0.3f, SurfaceChord), surface);

            return new AircraftVisual(root, propeller, elevator, leftAileron, rightAileron, rudder);
        }

        static Transform BuildWingHalf(Transform root, float side, Material body, Material accent, Material surface, Material navigationLight)
        {
            string name = side > 0f ? "RightWing" : "LeftWing";
            Transform wing = Shapes.Pivot(root, name, new Vector3(0f, 0.13f, 0.12f), Quaternion.Euler(0f, 0f, side * DihedralDegrees));
            Shapes.Box(wing, "Panel", new Vector3(side * HalfSpan * 0.5f, 0f, 0f), new Vector3(HalfSpan, 0.035f, WingChord), body);
            Shapes.Box(wing, "Tip", new Vector3(side * (HalfSpan + 0.02f), 0f, -0.015f), new Vector3(0.04f, 0.04f, WingChord + SurfaceChord), accent);
            Shapes.Primitive(PrimitiveType.Sphere, wing, "NavigationLight", new Vector3(side * (HalfSpan + 0.045f), 0f, 0.03f), Quaternion.identity, Vector3.one * 0.04f, navigationLight);
            Transform aileron = Shapes.Pivot(wing, "Aileron", new Vector3(side * 1.0f, 0f, -WingChord * 0.5f), Quaternion.identity);
            Shapes.Box(aileron, "AileronPanel", new Vector3(0f, 0f, -SurfaceChord * 0.5f), new Vector3(0.8f, 0.025f, SurfaceChord), surface);
            return aileron;
        }
    }
}
