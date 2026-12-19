using UnityEngine;

namespace Flightsim.Viewer
{
    public static class Airfield
    {
        const float RunwayLength = 800f;
        const float RunwayWidth = 30f;
        const float PaintHeight = 0.11f;

        public static void Build()
        {
            var root = new GameObject("Airfield").transform;
            Material asphalt = Shapes.Lit(new Color(0.2f, 0.2f, 0.22f), 0.25f);
            Material concrete = Shapes.Lit(new Color(0.5f, 0.5f, 0.5f), 0.2f);
            Material paint = Shapes.Lit(new Color(0.93f, 0.93f, 0.9f), 0.3f);
            Material wall = Shapes.Lit(new Color(0.64f, 0.68f, 0.72f), 0.35f);
            Material roof = Shapes.Lit(new Color(0.33f, 0.36f, 0.4f), 0.4f, 0.4f);
            Material glass = Shapes.Lit(new Color(0.12f, 0.2f, 0.28f), 0.9f, 0.6f);

            Shapes.Box(root, "Runway", new Vector3(0f, 0.05f, 0f), new Vector3(RunwayWidth, 0.1f, RunwayLength), asphalt);
            AddMarkings(root, paint);
            Shapes.Box(root, "Taxiway", new Vector3(-21f, 0.045f, 0f), new Vector3(12f, 0.09f, 14f), asphalt);
            Shapes.Box(root, "Apron", new Vector3(-60f, 0.04f, 0f), new Vector3(70f, 0.08f, 130f), concrete);
            AddHangar(root, new Vector3(-82f, 0f, -38f), wall, roof);
            AddHangar(root, new Vector3(-82f, 0f, -8f), wall, roof);
            AddTower(root, new Vector3(-72f, 0f, 48f), wall, roof, glass);
            StaticBatchingUtility.Combine(root.gameObject);
        }

        static void AddMarkings(Transform root, Material paint)
        {
            for (float z = -RunwayLength * 0.5f + 60f; z <= RunwayLength * 0.5f - 60f; z += 30f)
            {
                Shapes.Box(root, "Centerline", new Vector3(0f, PaintHeight, z), new Vector3(0.9f, 0.02f, 15f), paint);
            }
            foreach (float side in new[] { -1f, 1f })
            {
                Shapes.Box(root, "Edge", new Vector3(side * (RunwayWidth * 0.5f - 0.8f), PaintHeight, 0f), new Vector3(0.6f, 0.02f, RunwayLength), paint);
                for (int stripe = 0; stripe < 4; ++stripe)
                {
                    float x = 2.6f + stripe * 3f;
                    float z = side * (RunwayLength * 0.5f - 22f);
                    Shapes.Box(root, "Threshold", new Vector3(x, PaintHeight, z), new Vector3(1.8f, 0.02f, 30f), paint);
                    Shapes.Box(root, "Threshold", new Vector3(-x, PaintHeight, z), new Vector3(1.8f, 0.02f, 30f), paint);
                }
            }
        }

        static void AddHangar(Transform root, Vector3 position, Material wall, Material roof)
        {
            Shapes.Box(root, "Hangar", position + new Vector3(0f, 4f, 0f), new Vector3(20f, 8f, 24f), wall);
            Shapes.Box(root, "HangarRoof", position + new Vector3(0f, 8.3f, 0f), new Vector3(21f, 0.6f, 25f), roof);
        }

        static void AddTower(Transform root, Vector3 position, Material wall, Material roof, Material glass)
        {
            Shapes.Box(root, "Tower", position + new Vector3(0f, 6f, 0f), new Vector3(4.5f, 12f, 4.5f), wall);
            Shapes.Box(root, "TowerCab", position + new Vector3(0f, 13.5f, 0f), new Vector3(6.5f, 3f, 6.5f), glass);
            Shapes.Box(root, "TowerRoof", position + new Vector3(0f, 15.3f, 0f), new Vector3(7.5f, 0.6f, 7.5f), roof);
        }
    }
}
