using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace Flightsim.Viewer
{
    public static class World
    {
        public const int TerrainSeed = 1903;
        public const float FarClip = 9000f;

        static readonly Color HazeColor = new Color(0.74f, 0.8f, 0.87f);
        static readonly Color SunColor = new Color(1f, 0.95f, 0.87f);

        public static void Configure(Camera camera, Transform aircraft)
        {
            ConfigureCamera(camera);
            ConfigureAtmosphere();
            TerrainLayout layout = TerrainLayout.Generate(TerrainSeed);
            Ground.Create(aircraft, TerrainTexture.Create(layout));
            Forest.Create(aircraft, layout, TerrainSeed);
            Airfield.Build();
        }

        static void ConfigureCamera(Camera camera)
        {
            camera.nearClipPlane = 0.2f;
            camera.farClipPlane = FarClip;
            camera.fieldOfView = 55f;
            UniversalAdditionalCameraData data = camera.GetUniversalAdditionalCameraData();
            data.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
            data.antialiasingQuality = AntialiasingQuality.High;
        }

        static void ConfigureAtmosphere()
        {
            RenderSettings.fog = true;
            RenderSettings.fogMode = FogMode.Linear;
            RenderSettings.fogColor = HazeColor;
            RenderSettings.fogStartDistance = 700f;
            RenderSettings.fogEndDistance = 5500f;

            Light sun = RenderSettings.sun != null ? RenderSettings.sun : Object.FindFirstObjectByType<Light>();
            if (sun == null)
            {
                return;
            }
            sun.transform.rotation = Quaternion.Euler(40f, -35f, 0f);
            sun.color = SunColor;
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = 0.8f;
        }
    }
}
