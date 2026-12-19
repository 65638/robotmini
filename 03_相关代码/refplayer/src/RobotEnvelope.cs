using UnityEngine;

namespace RoboMini
{
    public sealed class RobotEnvelope : MonoBehaviour
    {
        // User-selected simulation constraints, not a claim about official competition rules.
        public Vector3 foldedSize = new Vector3(.3f, .4f, .3f);
        public Vector3 expandedSize = new Vector3(.6f, .7f, .6f);
        Renderer[] meshes;
        public Bounds CurrentBounds { get; private set; }
        void Awake() => meshes = GetComponentsInChildren<Renderer>();
        public Bounds Measure()
        {
            if (meshes == null) meshes = GetComponentsInChildren<Renderer>();
            Bounds bounds = new Bounds(); bool first = true;
            foreach (var r in meshes)
            {
                Bounds local = r.localBounds;
                Matrix4x4 toRoot = transform.worldToLocalMatrix * r.transform.localToWorldMatrix;
                for (int i = 0; i < 8; i++)
                {
                    Vector3 p = local.center + Vector3.Scale(local.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
                    p = toRoot.MultiplyPoint3x4(p);
                    if (first) { bounds = new Bounds(p, Vector3.zero); first = false; } else bounds.Encapsulate(p);
                }
            }
            CurrentBounds = bounds; return bounds;
        }
        public bool Fits(bool folded)
        {
            Bounds b = Measure(); Vector3 limit = folded ? foldedSize : expandedSize;
            return b.min.x >= -limit.x / 2 - .001f && b.max.x <= limit.x / 2 + .001f && b.min.z >= -limit.z / 2 - .001f && b.max.z <= limit.z / 2 + .001f && b.min.y >= -.003f && b.max.y <= limit.y + .001f;
        }
    }
}
