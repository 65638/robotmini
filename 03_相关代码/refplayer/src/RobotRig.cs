using System;
using System.Collections.Generic;
using UnityEngine;

namespace RoboMini
{
    [Serializable] public class JointData
    {
        public string name, type;
        public float lower, upper;
    }
    [Serializable] public class RobotData { public JointData[] joints; }

    public sealed class RobotRig : MonoBehaviour
    {
        public TextAsset jointDefinitions;
        public bool singleArm;
        public int ArmCount => singleArm ? 1 : 2;
        public RobotEnvelope envelope;
        public ArmPhysics physicsRig;
        public bool motionBlocked;
        public sealed class Joint
        {
            public Transform node;
            public Quaternion rest;
            public Vector3 axis;
            public Vector3 restPosition;
            public bool prismatic;
            public float min, max, angle;
            public void Set(float radians)
            {
                angle = Mathf.Clamp(radians, min, max);
                if (prismatic) node.localPosition = restPosition + rest * axis * angle;
                else node.localRotation = rest * Quaternion.AngleAxis(angle * Mathf.Rad2Deg, axis);
            }
            public Vector3 WorldAxis => node.TransformDirection(axis);
        }
        public sealed class Arm
        {
            public Joint[] joints;
            public Joint[] fingers = new Joint[2];
            public Transform tcp;
            public Vector3 targetLocal;
            public bool open = true;
            public Rigidbody held;
            public Transform originalParent;
            public FixedJoint graspJoint;
            public float[] previousAngles;
            public float Error(Transform body) => Vector3.Distance(tcp.position, body.TransformPoint(targetLocal));
        }
        public readonly Dictionary<string, Joint> joints = new Dictionary<string, Joint>();
        public readonly Arm[] arms = { new Arm(), new Arm() };
        public int selected;
        public bool ready;

        public static Transform Find(Transform root, string name)
        {
            foreach (var t in root.GetComponentsInChildren<Transform>(true)) if (t.name == name) return t;
            throw new InvalidOperationException("Missing transform: " + name);
        }
        void Awake() => Initialize();
        public void Initialize()
        {
            if (ready) return;
            var data = JsonUtility.FromJson<RobotData>(jointDefinitions.text);
            foreach (var d in data.joints)
            {
                if (d.type == "fixed") continue;
                var t = Find(transform, d.name);
                // FBX changes handedness. An angular axis has the opposite sign to a position vector.
                var axis = t.InverseTransformPoint(Find(t, "Axis_" + d.name).position).normalized * (d.type == "prismatic" ? 1 : -1);
                joints.Add(d.name, new Joint { node = t, axis = axis, rest = t.localRotation, restPosition = t.localPosition, prismatic = d.type == "prismatic", min = d.lower, max = d.upper });
            }
            for (int s = 0; s < ArmCount; s++)
            {
                string side = s == 0 ? "left" : "right";
                var a = arms[s];
                a.joints = new Joint[singleArm ? 4 : 7];
                a.previousAngles = new float[a.joints.Length];
                for (int i = 0; i < a.joints.Length; i++) a.joints[i] = joints[(singleArm ? "OM_joint" : "OA_openarm_" + side + "_joint") + (i + 1)];
                for (int i = 0; i < 2; i++) a.fingers[i] = joints[singleArm ? "OM_gripper_" + (i == 0 ? "left" : "right") + "_joint" : "OA_openarm_" + side + "_finger_joint" + (i + 1)];
                a.tcp = Find(transform, "TCP_" + (singleArm ? "single" : side));
            }
            ready = true;
            envelope = GetComponent<RobotEnvelope>();
            Home();
            physicsRig = GetComponent<ArmPhysics>(); physicsRig.Initialize(this);
        }
        public void Home()
        {
            for (int s = 0; s < ArmCount; s++)
            {
                Release(s);
                var a = arms[s];
                foreach (var j in a.joints) j.Set(0);
                if (singleArm) { a.joints[1].Set(-1.3f); a.joints[2].Set(1.4f); a.joints[3].Set(-1.7f); }
                a.targetLocal = transform.InverseTransformPoint(a.tcp.position);
                a.open = true;
                SetFingers(s);
            }
            if (physicsRig) physicsRig.Synchronize(true);
        }
        public void MoveTarget(Vector3 localDelta)
        {
            var a = arms[selected];
            a.targetLocal += localDelta;
            a.targetLocal.x = Mathf.Clamp(a.targetLocal.x, -.28f, .28f);
            a.targetLocal.y = Mathf.Clamp(a.targetLocal.y, .025f, .68f);
            a.targetLocal.z = Mathf.Clamp(a.targetLocal.z, -.28f, .28f);
        }
        public void Tick(float dt)
        {
            motionBlocked = false;
            for (int i = 0; i < ArmCount; i++)
            {
                var a = arms[i]; float[] previous = a.previousAngles;
                for (int j = 0; j < previous.Length; j++) previous[j] = a.joints[j].angle;
                Solve(a, 3, dt * .5f);
                if (!envelope.Fits(false) || !physicsRig.ClearOfArena())
                {
                    for (int j = 0; j < previous.Length; j++) a.joints[j].Set(previous[j]);
                    a.targetLocal = transform.InverseTransformPoint(a.tcp.position); motionBlocked = true;
                }
                if (a.held && !a.graspJoint) Release(i);
            }
            physicsRig.Synchronize();
        }
        void Solve(Arm a, int passes, float maxStep)
        {
            Vector3 target = transform.TransformPoint(a.targetLocal);
            for (int iteration = 0; iteration < passes; iteration++)
            {
                if (Vector3.SqrMagnitude(a.tcp.position - target) < .000009f) break;
                for (int j = a.joints.Length - 1; j >= 0; j--)
                {
                    var joint = a.joints[j];
                    Vector3 axis = joint.WorldAxis;
                    var current = Vector3.ProjectOnPlane(a.tcp.position - joint.node.position, axis);
                    var desired = Vector3.ProjectOnPlane(target - joint.node.position, axis);
                    if (current.sqrMagnitude < 1e-8f || desired.sqrMagnitude < 1e-8f) continue;
                    float step = Vector3.SignedAngle(current, desired, axis) * Mathf.Deg2Rad;
                    joint.Set(joint.angle + Mathf.Clamp(step, -maxStep, maxStep));
                }
            }
        }
        public void ToggleGripper(Rigidbody[] resources)
        {
            var a = arms[selected];
            a.open = !a.open;
            if (a.open) Release(selected);
            else
            {
                Rigidbody nearest = null;
                float distance = .045f;
                foreach (var r in resources)
                {
                    if (!r || r == arms[1 - selected].held) continue;
                    float d = Vector3.Distance(a.tcp.position, r.worldCenterOfMass);
                    if (d < distance) { nearest = r; distance = d; }
                }
                if (nearest)
                {
                    a.held = nearest;
                    a.originalParent = nearest.transform.parent;
                    physicsRig.Synchronize(true);
                    physicsRig.IgnoreHeldContacts(nearest, true);
                    a.graspJoint = nearest.gameObject.AddComponent<FixedJoint>();
                    a.graspJoint.autoConfigureConnectedAnchor = false;
                    a.graspJoint.anchor = nearest.transform.InverseTransformPoint(a.tcp.position);
                    a.graspJoint.connectedBody = physicsRig.grippers[selected];
                    a.graspJoint.connectedAnchor = Vector3.zero;
                    a.graspJoint.breakForce = 12; a.graspJoint.breakTorque = 2;
                    a.graspJoint.enableCollision = false;
                }
            }
            SetFingers(selected);
        }
        public void Release(int side)
        {
            var a = arms[side];
            if (!a.held) return;
            physicsRig.IgnoreHeldContacts(a.held, false);
            if (a.graspJoint) Destroy(a.graspJoint);
            a.graspJoint = null;
            a.held = null;
        }
        void SetFingers(int side)
        {
            foreach (var j in arms[side].fingers) j.Set(singleArm ? (arms[side].open ? .02f : -.011f) : arms[side].open ? (side == 0 ? .55f : -.55f) : 0);
        }
        public void AnimateWheels(Vector3 localVelocity, float yawRate, float dt)
        {
            foreach (var prefix in new[] { "left_front", "right_front", "left_back", "right_back" })
            {
                var pivot = joints["RM_" + prefix + "_pivot_joint"];
                var wheel = joints["RM_" + prefix + "_wheel_joint"];
                Vector3 p = transform.InverseTransformPoint(pivot.node.position);
                Vector3 v = localVelocity + Vector3.Cross(Vector3.up * yawRate, p);
                float speed = new Vector2(v.x, v.z).magnitude;
                if (speed < .001f) continue;
                pivot.Set(-Mathf.Atan2(v.x, v.z));
                wheel.Set(wheel.angle + speed * dt / .04015f);
            }
        }
    }
}
