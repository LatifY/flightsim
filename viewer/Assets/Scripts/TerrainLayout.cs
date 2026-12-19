using System;
using System.Collections.Generic;
using UnityEngine;

namespace Flightsim.Viewer
{
    public enum FieldKind
    {
        Meadow,
        Crop,
        Wheat,
        Plowed,
        Forest,
    }

    public readonly struct Field
    {
        public readonly Rect Area;
        public readonly FieldKind Kind;
        public readonly bool RowsAlongX;
        public readonly float Tint;

        public Field(Rect area, FieldKind kind, bool rowsAlongX, float tint)
        {
            Area = area;
            Kind = kind;
            RowsAlongX = rowsAlongX;
            Tint = tint;
        }
    }

    public sealed class TerrainLayout
    {
        public const float TileSize = 2000f;
        public const float RoadWidth = 8f;
        public const float MinimumField = 90f;
        public const float MaximumField = 260f;
        public const float ForestSpacing = 16f;
        public const float HedgeSpacing = 16f;
        public const float HedgeChance = 0.3f;

        public static readonly Rect AirfieldClearing = new Rect(-130f, -470f, 200f, 940f);
        public static readonly Rect FieldArea = new Rect(-TileSize * 0.5f + RoadWidth * 0.5f, -TileSize * 0.5f + RoadWidth * 0.5f, TileSize - RoadWidth, TileSize - RoadWidth);

        readonly List<Field> fields = new List<Field>();
        readonly List<Vector2> trees = new List<Vector2>();
        readonly System.Random random;

        TerrainLayout(int seed)
        {
            random = new System.Random(seed);
            Split(FieldArea);
            foreach (Field field in fields)
            {
                PlantTrees(field);
            }
        }

        public IReadOnlyList<Field> Fields => fields;
        public IReadOnlyList<Vector2> Trees => trees;

        public static TerrainLayout Generate(int seed)
        {
            return new TerrainLayout(seed);
        }

        void Split(Rect area)
        {
            bool splitAlongX = area.width >= area.height;
            float length = splitAlongX ? area.width : area.height;
            if (length <= MaximumField || length < 2f * MinimumField)
            {
                fields.Add(CreateField(area));
                return;
            }

            float cut = Mathf.Clamp(length * Range(0.35f, 0.65f), MinimumField, length - MinimumField);
            if (splitAlongX)
            {
                Split(new Rect(area.x, area.y, cut, area.height));
                Split(new Rect(area.x + cut, area.y, area.width - cut, area.height));
            }
            else
            {
                Split(new Rect(area.x, area.y, area.width, cut));
                Split(new Rect(area.x, area.y + cut, area.width, area.height - cut));
            }
        }

        Field CreateField(Rect area)
        {
            FieldKind kind = area.Overlaps(AirfieldClearing) ? FieldKind.Meadow : PickKind();
            return new Field(area, kind, area.width >= area.height, Range(-0.06f, 0.06f));
        }

        FieldKind PickKind()
        {
            double roll = random.NextDouble();
            if (roll < 0.18)
            {
                return FieldKind.Forest;
            }
            if (roll < 0.45)
            {
                return FieldKind.Crop;
            }
            if (roll < 0.65)
            {
                return FieldKind.Wheat;
            }
            return roll < 0.78 ? FieldKind.Plowed : FieldKind.Meadow;
        }

        void PlantTrees(Field field)
        {
            if (field.Kind == FieldKind.Forest)
            {
                PlantForest(field.Area);
            }
            else
            {
                PlantHedge(field.Area);
            }
        }

        void PlantForest(Rect area)
        {
            for (float z = area.yMin + ForestSpacing * 0.5f; z < area.yMax; z += ForestSpacing)
            {
                for (float x = area.xMin + ForestSpacing * 0.5f; x < area.xMax; x += ForestSpacing)
                {
                    float jitter = ForestSpacing * 0.35f;
                    AddTree(new Vector2(x + Range(-jitter, jitter), z + Range(-jitter, jitter)), area);
                }
            }
        }

        void PlantHedge(Rect area)
        {
            for (float x = area.xMin; x < area.xMax; x += HedgeSpacing)
            {
                if (random.NextDouble() < HedgeChance)
                {
                    AddTree(new Vector2(x, area.yMin), area);
                }
            }
            for (float z = area.yMin; z < area.yMax; z += HedgeSpacing)
            {
                if (random.NextDouble() < HedgeChance)
                {
                    AddTree(new Vector2(area.xMin, z), area);
                }
            }
        }

        void AddTree(Vector2 position, Rect field)
        {
            Rect allowed = Rect.MinMaxRect(Math.Max(field.xMin, FieldArea.xMin), Math.Max(field.yMin, FieldArea.yMin), field.xMax, field.yMax);
            if (allowed.Contains(position) && !AirfieldClearing.Contains(position))
            {
                trees.Add(position);
            }
        }

        float Range(float min, float max)
        {
            return min + (float)random.NextDouble() * (max - min);
        }
    }
}
