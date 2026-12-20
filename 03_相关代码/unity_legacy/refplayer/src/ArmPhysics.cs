using System.Collections.Generic;
using UnityEngine;

namespace RoboMini
{
    // Position servos with collision stops. Grasped resources remain dynamic rigidbodies.
    public sealed class ArmPhysics : MonoBehaviour
    {
        class Segment { public Transform from, to; public Rigidbody body; public CapsuleCollider collider; }
        readonly List<Segment> segments = new List<Segment>();
        readonly Collider[] overlaps = new Collider[32];
        public Rigidbody[] grippers;
        RobotRig rig;
        public void Initialize(RobotRig robot)
        {
            if (rig != null) return;
            rig = robot; grippers = new Rigidbody[rig.ArmCount];
            for (int side = 0; side < rig.ArmCount; side++)
            {
                var arm = rig.arms[side];
                for (int i = 0; i < arm.joints.Length; i++)
                {
                    var go = new GameObject("Arm contact " + side + "-" + i); go.layer = 10; go.transform.SetParent(transform, false);
                    var rb = go.AddComponent<Rigidbody>(); rb.isKinematic = true; rb.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
                    var capsule = go.AddComponent<CapsuleCollider>(); capsule.radius = rig.singleArm ? .012f : .01f; capsule.direction = 1;
                    segments.Add(new Segment { from = arm.joints[i].node, to = i + 1 < arm.joints.Length ? arm.joints[i + 1].node : arm.tcp, body = rb, collider = capsule });
                }
                var anchor = new GameObject("Grip anchor " + side); anchor.layer = 10; anchor.transform.SetParent(transform, false);
                grippers[side] = anchor.AddComponent<Rigidbody>(); grippers[side].isKinematic = true;
            }
            Synchronize(true);
        }
        public bool ClearOfArena()
        {
            foreach (var s in segments)
            {
                // Resources are layer 0 and may be pushed. Only arena solids block servo motion.
                int count = Physics.OverlapCapsuleNonAlloc(s.from.position, s.to.position, s.collider.radius, overlaps, 1 << 8, QueryTriggerInteraction.Ignore);
                if (count > 0) return false;
            }
            return true;
        }
        public void IgnoreHeldContacts(Rigidbody resource, bool ignore)
        {
            foreach (var collider in resource.GetComponents<Collider>())
                foreach (var s in segments) Physics.IgnoreCollision(collider, s.collider, ignore);
        }
        public void Synchronize(bool immediate = false)
        {
            foreach (var s in segments)
            {
                Vector3 delta = s.to.position - s.from.position;
                Vector3 mid = (s.to.position + s.from.position) / 2;
                Quaternion rotation = delta.sqrMagnitude > .0000001f ? Quaternion.FromToRotation(Vector3.up, delta.normalized) : Quaternion.identity;
                s.collider.height = Mathf.Max(s.collider.radius * 2, delta.magnitude + 2 * s.collider.radius);
                if (immediate) { s.body.position = mid; s.body.rotation = rotation; }
                else { s.body.MovePosition(mid); s.body.MoveRotation(rotation); }
            }
            for (int i = 0; i < grippers.Length; i++)
            {
                var tcp = rig.arms[i].tcp;
                if (immediate) { grippers[i].position = tcp.position; grippers[i].rotation = tcp.rotation; }
                else { grippers[i].MovePosition(tcp.position); grippers[i].MoveRotation(tcp.rotation); }
            }
        }
    }
}
