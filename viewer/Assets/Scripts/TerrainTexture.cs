using UnityEngine;

namespace Flightsim.Viewer
{
    public static class TerrainTexture
    {
        public const int Pixels = 2048;
        const float RowPeriod = 7f;
        const float RowContrast = 0.07f;
        const float NoiseContrast = 0.05f;
        const float HedgeWidth = 1.6f;

        static readonly Color RoadColor = new Color(0.56f, 0.54f, 0.49f);
        static readonly Color HedgeColor = new Color(0.2f, 0.31f, 0.15f);

        public static Texture2D Create(TerrainLayout layout)
        {
            var pixels = new Color32[Pixels * Pixels];
            Fill(pixels, RoadColor);
            foreach (Field field in layout.Fields)
            {
                Paint(pixels, field);
            }

            var texture = new Texture2D(Pixels, Pixels, TextureFormat.RGBA32, true)
            {
                name = "Terrain",
                wrapMode = TextureWrapMode.Repeat,
                filterMode = FilterMode.Trilinear,
                anisoLevel = 8,
            };
            texture.SetPixels32(pixels);
            texture.Apply(true, true);
            return texture;
        }

        public static Color BaseColor(FieldKind kind)
        {
            return kind switch
            {
                FieldKind.Crop => new Color(0.31f, 0.47f, 0.2f),
                FieldKind.Wheat => new Color(0.71f, 0.64f, 0.37f),
                FieldKind.Plowed => new Color(0.44f, 0.35f, 0.25f),
                FieldKind.Forest => new Color(0.17f, 0.28f, 0.13f),
                _ => new Color(0.38f, 0.53f, 0.26f),
            };
        }

        static void Fill(Color32[] pixels, Color color)
        {
            for (int i = 0; i < pixels.Length; ++i)
            {
                pixels[i] = Shade(color, Noise(i % Pixels, i / Pixels));
            }
        }

        static void Paint(Color32[] pixels, Field field)
        {
            Color baseColor = BaseColor(field.Kind) * (1f + field.Tint);
            bool rows = field.Kind is FieldKind.Crop or FieldKind.Wheat or FieldKind.Plowed;
            for (int py = ToPixel(field.Area.yMin); py < ToPixel(field.Area.yMax); ++py)
            {
                for (int px = ToPixel(field.Area.xMin); px < ToPixel(field.Area.xMax); ++px)
                {
                    Vector2 point = ToMeters(px, py);
                    float shade = Noise(px, py);
                    if (rows)
                    {
                        float along = field.RowsAlongX ? point.y : point.x;
                        shade += RowContrast * Mathf.Sin(along * 2f * Mathf.PI / RowPeriod);
                    }
                    Color color = IsEdge(field.Area, point) ? HedgeColor : baseColor;
                    pixels[py * Pixels + px] = Shade(color, shade);
                }
            }
        }

        static bool IsEdge(Rect area, Vector2 point)
        {
            return point.x - area.xMin < HedgeWidth || area.xMax - point.x < HedgeWidth || point.y - area.yMin < HedgeWidth || area.yMax - point.y < HedgeWidth;
        }

        static int ToPixel(float meters)
        {
            return Mathf.Clamp(Mathf.RoundToInt((meters / TerrainLayout.TileSize + 0.5f) * Pixels), 0, Pixels);
        }

        static Vector2 ToMeters(int px, int py)
        {
            float scale = TerrainLayout.TileSize / Pixels;
            return new Vector2((px + 0.5f) * scale - TerrainLayout.TileSize * 0.5f, (py + 0.5f) * scale - TerrainLayout.TileSize * 0.5f);
        }

        static float Noise(int x, int y)
        {
            uint hash = (uint)(x * 374761393 + y * 668265263);
            hash = (hash ^ (hash >> 13)) * 1274126177u;
            hash ^= hash >> 16;
            return ((hash & 0xFFFF) / 65535f - 0.5f) * 2f * NoiseContrast;
        }

        static Color32 Shade(Color color, float shade)
        {
            return (Color32)(color * (1f + shade));
        }
    }
}
