using UnityEngine;
using UnityEngine.Rendering;

namespace Flightsim.Viewer
{
    public sealed class Ground : MonoBehaviour
    {
        public const float Extent = 16000f;

        Transform target;

        public static void Create(Transform target, Texture2D texture)
        {
            var ground = new GameObject("Ground");
            ground.AddComponent<MeshFilter>().sharedMesh = Quad();
            var renderer = ground.AddComponent<MeshRenderer>();
            Material material = Shapes.Lit(Color.white, 0.08f);
            material.mainTexture = texture;
            renderer.sharedMaterial = material;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            ground.AddComponent<Ground>().target = target;
        }

        public static Vector2Int TileOf(Vector3 position)
        {
            return new Vector2Int(Mathf.RoundToInt(position.x / TerrainLayout.TileSize), Mathf.RoundToInt(position.z / TerrainLayout.TileSize));
        }

        void LateUpdate()
        {
            Vector2Int tile = TileOf(target.position);
            transform.position = new Vector3(tile.x * TerrainLayout.TileSize, 0f, tile.y * TerrainLayout.TileSize);
        }

        static Mesh Quad()
        {
            float half = Extent * 0.5f;
            float uvHalf = half / TerrainLayout.TileSize;
            var mesh = new Mesh { name = "GroundQuad" };
            mesh.SetVertices(new[] { new Vector3(-half, 0f, -half), new Vector3(-half, 0f, half), new Vector3(half, 0f, half), new Vector3(half, 0f, -half) });
            mesh.SetUVs(0, new[] { new Vector2(0.5f - uvHalf, 0.5f - uvHalf), new Vector2(0.5f - uvHalf, 0.5f + uvHalf), new Vector2(0.5f + uvHalf, 0.5f + uvHalf), new Vector2(0.5f + uvHalf, 0.5f - uvHalf) });
            mesh.SetTriangles(new[] { 0, 1, 2, 0, 2, 3 }, 0);
            mesh.RecalculateNormals();
            mesh.bounds = new Bounds(Vector3.zero, new Vector3(Extent, 1f, Extent));
            return mesh;
        }
    }
}
