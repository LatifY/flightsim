using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace Flightsim.Viewer
{
    public sealed class Forest : MonoBehaviour
    {
        public const float CellSize = 500f;
        public const float TreeHeight = 16f;
        const int TileRadius = 1;
        const int BatchSize = 1023;
        const int ConeSegments = 7;

        readonly List<TreeBatch> batches = new List<TreeBatch>();
        Transform target;
        Mesh crown;
        Mesh trunk;
        Material crownMaterial;
        Material trunkMaterial;
        List<TreeCell> cells;
        Vector2Int centerTile = new Vector2Int(int.MinValue, int.MinValue);

        public static void Create(Transform target, TerrainLayout layout, int seed)
        {
            var forest = new GameObject("Forest").AddComponent<Forest>();
            forest.target = target;
            forest.crown = new LowPolyMesh().AddCone(ConeSegments, 2.4f, 1.6f, 7.5f).AddCone(ConeSegments, 1.7f, 4.8f, 10.5f).Build("TreeCrown");
            forest.trunk = new LowPolyMesh().AddPrism(5, 0.28f, 0f, 2f).Build("TreeTrunk");
            forest.crownMaterial = Shapes.Lit(new Color(0.16f, 0.33f, 0.15f), 0.15f);
            forest.trunkMaterial = Shapes.Lit(new Color(0.33f, 0.24f, 0.16f), 0.1f);
            forest.cells = TreeCell.Group(layout, seed);
        }

        void Update()
        {
            Vector2Int tile = Ground.TileOf(target.position);
            if (tile != centerTile)
            {
                Place(tile);
            }
            Draw(crown, crownMaterial);
            Draw(trunk, trunkMaterial);
        }

        void Place(Vector2Int tile)
        {
            centerTile = tile;
            batches.Clear();
            for (int dz = -TileRadius; dz <= TileRadius; ++dz)
            {
                for (int dx = -TileRadius; dx <= TileRadius; ++dx)
                {
                    var offset = new Vector3((tile.x + dx) * TerrainLayout.TileSize, 0f, (tile.y + dz) * TerrainLayout.TileSize);
                    foreach (TreeCell cell in cells)
                    {
                        batches.AddRange(cell.Batches(offset, BatchSize));
                    }
                }
            }
        }

        void Draw(Mesh mesh, Material material)
        {
            var renderParams = new RenderParams(material) { shadowCastingMode = ShadowCastingMode.Off, receiveShadows = true };
            foreach (TreeBatch batch in batches)
            {
                renderParams.worldBounds = batch.Bounds;
                Graphics.RenderMeshInstanced(renderParams, mesh, 0, batch.Matrices);
            }
        }
    }

    public readonly struct TreeBatch
    {
        public readonly Matrix4x4[] Matrices;
        public readonly Bounds Bounds;

        public TreeBatch(Matrix4x4[] matrices, Bounds bounds)
        {
            Matrices = matrices;
            Bounds = bounds;
        }
    }

    public sealed class TreeCell
    {
        readonly List<Matrix4x4> trees = new List<Matrix4x4>();
        readonly Rect area;

        TreeCell(Rect area)
        {
            this.area = area;
        }

        public int Count => trees.Count;

        public static List<TreeCell> Group(TerrainLayout layout, int seed)
        {
            var random = new System.Random(seed);
            int across = Mathf.CeilToInt(TerrainLayout.TileSize / Forest.CellSize);
            float origin = -TerrainLayout.TileSize * 0.5f;
            var grid = new TreeCell[across * across];
            for (int z = 0; z < across; ++z)
            {
                for (int x = 0; x < across; ++x)
                {
                    grid[z * across + x] = new TreeCell(new Rect(origin + x * Forest.CellSize, origin + z * Forest.CellSize, Forest.CellSize, Forest.CellSize));
                }
            }

            foreach (Vector2 position in layout.Trees)
            {
                int x = Mathf.Clamp(Mathf.FloorToInt((position.x - origin) / Forest.CellSize), 0, across - 1);
                int z = Mathf.Clamp(Mathf.FloorToInt((position.y - origin) / Forest.CellSize), 0, across - 1);
                grid[z * across + x].trees.Add(RandomTree(position, random));
            }
            return new List<TreeCell>(grid);
        }

        public IEnumerable<TreeBatch> Batches(Vector3 offset, int batchSize)
        {
            var bounds = new Bounds(offset + new Vector3(area.center.x, Forest.TreeHeight * 0.5f, area.center.y), new Vector3(area.width + 10f, Forest.TreeHeight + 2f, area.height + 10f));
            Matrix4x4 translation = Matrix4x4.Translate(offset);
            for (int start = 0; start < trees.Count; start += batchSize)
            {
                var matrices = new Matrix4x4[Mathf.Min(batchSize, trees.Count - start)];
                for (int i = 0; i < matrices.Length; ++i)
                {
                    matrices[i] = translation * trees[start + i];
                }
                yield return new TreeBatch(matrices, bounds);
            }
        }

        static Matrix4x4 RandomTree(Vector2 position, System.Random random)
        {
            float scale = 0.75f + 0.6f * (float)random.NextDouble();
            var rotation = Quaternion.Euler(0f, (float)random.NextDouble() * 360f, 0f);
            return Matrix4x4.TRS(new Vector3(position.x, 0f, position.y), rotation, Vector3.one * scale);
        }
    }
}
