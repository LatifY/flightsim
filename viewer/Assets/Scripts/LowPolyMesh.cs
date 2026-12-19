using System.Collections.Generic;
using UnityEngine;

namespace Flightsim.Viewer
{
    public sealed class LowPolyMesh
    {
        readonly List<Vector3> vertices = new List<Vector3>();

        public LowPolyMesh AddCone(int segments, float radius, float baseHeight, float apexHeight)
        {
            var apex = new Vector3(0f, apexHeight, 0f);
            for (int i = 0; i < segments; ++i)
            {
                Vector3 a = Ring(i, segments, radius, baseHeight);
                Vector3 b = Ring(i + 1, segments, radius, baseHeight);
                AddTriangle(a, apex, b);
                AddTriangle(a, b, new Vector3(0f, baseHeight, 0f));
            }
            return this;
        }

        public LowPolyMesh AddPrism(int segments, float radius, float bottom, float top)
        {
            for (int i = 0; i < segments; ++i)
            {
                Vector3 a = Ring(i, segments, radius, bottom);
                Vector3 b = Ring(i + 1, segments, radius, bottom);
                Vector3 c = Ring(i + 1, segments, radius, top);
                Vector3 d = Ring(i, segments, radius, top);
                AddTriangle(a, d, c);
                AddTriangle(a, c, b);
            }
            return this;
        }

        public Mesh Build(string name)
        {
            var triangles = new int[vertices.Count];
            for (int i = 0; i < triangles.Length; ++i)
            {
                triangles[i] = i;
            }

            var mesh = new Mesh { name = name };
            mesh.SetVertices(vertices);
            mesh.SetTriangles(triangles, 0);
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            return mesh;
        }

        void AddTriangle(Vector3 a, Vector3 b, Vector3 c)
        {
            vertices.Add(a);
            vertices.Add(b);
            vertices.Add(c);
        }

        static Vector3 Ring(int index, int segments, float radius, float height)
        {
            float angle = index * 2f * Mathf.PI / segments;
            return new Vector3(Mathf.Cos(angle) * radius, height, Mathf.Sin(angle) * radius);
        }
    }
}
