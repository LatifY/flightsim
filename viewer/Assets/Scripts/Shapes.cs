using UnityEngine;
using UnityEngine.Rendering;

namespace Flightsim.Viewer
{
    public static class Shapes
    {
        const string LitShader = "Universal Render Pipeline/Lit";

        public static Material Lit(Color color, float smoothness, float metallic = 0f)
        {
            var material = new Material(Shader.Find(LitShader)) { color = color, enableInstancing = true };
            material.SetFloat("_Smoothness", smoothness);
            material.SetFloat("_Metallic", metallic);
            return material;
        }

        public static Material Glowing(Color color)
        {
            Material material = Lit(color, 0.6f);
            material.EnableKeyword("_EMISSION");
            material.SetColor("_EmissionColor", color * 2.5f);
            return material;
        }

        public static Transform Pivot(Transform parent, string name, Vector3 position, Quaternion rotation)
        {
            var pivot = new GameObject(name).transform;
            pivot.SetParent(parent, false);
            pivot.localPosition = position;
            pivot.localRotation = rotation;
            return pivot;
        }

        public static Transform Box(Transform parent, string name, Vector3 position, Vector3 size, Material material)
        {
            return Primitive(PrimitiveType.Cube, parent, name, position, Quaternion.identity, size, material);
        }

        public static Transform Primitive(PrimitiveType type, Transform parent, string name, Vector3 position, Quaternion rotation, Vector3 scale, Material material)
        {
            var shape = GameObject.CreatePrimitive(type);
            shape.name = name;
            Object.Destroy(shape.GetComponent<Collider>());
            var renderer = shape.GetComponent<MeshRenderer>();
            renderer.sharedMaterial = material;
            renderer.shadowCastingMode = ShadowCastingMode.On;
            Transform transform = shape.transform;
            transform.SetParent(parent, false);
            transform.localPosition = position;
            transform.localRotation = rotation;
            transform.localScale = scale;
            return transform;
        }
    }
}
