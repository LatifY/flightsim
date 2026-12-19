using NUnit.Framework;
using UnityEngine;

namespace Flightsim.Viewer.Tests
{
    public class TerrainTests
    {
        const float Tolerance = 1e-4f;

        [Test]
        public void SameSeedGivesSameTerrain()
        {
            TerrainLayout first = TerrainLayout.Generate(7);
            TerrainLayout second = TerrainLayout.Generate(7);

            Assert.AreEqual(first.Fields.Count, second.Fields.Count);
            Assert.AreEqual(first.Trees.Count, second.Trees.Count);
            Assert.AreEqual(first.Trees[10], second.Trees[10]);
        }

        [Test]
        public void FieldsTileTheAreaInsideTheRoads()
        {
            TerrainLayout layout = TerrainLayout.Generate(7);
            float area = 0f;
            foreach (Field field in layout.Fields)
            {
                area += field.Area.width * field.Area.height;
                Assert.GreaterOrEqual(Mathf.Min(field.Area.width, field.Area.height), TerrainLayout.MinimumField - Tolerance);
            }

            Rect inside = TerrainLayout.FieldArea;
            Assert.AreEqual(inside.width * inside.height, area, 1f);
        }

        [Test]
        public void AirfieldStaysClearOfTreesAndCrops()
        {
            TerrainLayout layout = TerrainLayout.Generate(7);

            foreach (Vector2 tree in layout.Trees)
            {
                Assert.IsFalse(TerrainLayout.AirfieldClearing.Contains(tree));
            }
            foreach (Field field in layout.Fields)
            {
                if (field.Area.Overlaps(TerrainLayout.AirfieldClearing))
                {
                    Assert.AreEqual(FieldKind.Meadow, field.Kind);
                }
            }
        }

        [Test]
        public void TreeCountStaysWithinTheRenderingBudget()
        {
            TerrainLayout layout = TerrainLayout.Generate(World.TerrainSeed);
            Assert.Less(layout.Trees.Count, 6000);
        }

        [Test]
        public void EveryTreeLandsInExactlyOneCell()
        {
            TerrainLayout layout = TerrainLayout.Generate(World.TerrainSeed);
            int total = 0;
            foreach (TreeCell cell in TreeCell.Group(layout, World.TerrainSeed))
            {
                total += cell.Count;
            }
            Assert.AreEqual(layout.Trees.Count, total);
        }
    }
}
