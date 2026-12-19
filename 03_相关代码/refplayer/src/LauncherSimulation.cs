using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

namespace RoboMini
{
    [DefaultExecutionOrder(100)]
    public sealed class LauncherSimulation : MonoBehaviour
    {
        public ArenaDriver driver;
        public Transform yawPivot, pitchPivot, muzzle;
        public Camera sensorCamera;
        public TargetBank[] banks;
        public Material ballMaterial, trailMaterial;
        public Ballistics.Parameters air = new Ballistics.Parameters();
        public string side = "blue";
        public float yawDeg, pitchDeg = 12, desiredYaw, desiredPitch = 12, exitSpeed = 8;
        public int authorized = 10, issued = 10, fired, shotSequence;
        public int Ammo => issued - fired;
        public TargetBank OwnBank => banks[0];
        public int ActiveBalls => balls.Count;
        public float simulationTime;
        public Vector3 launchPivot => pitchPivot.position;
        public string lastResult = "方向键瞄准 · Enter 发球";
        float lastFire = -1;
        readonly List<Ball> balls = new List<Ball>();
        readonly Stack<GameObject> pool = new Stack<GameObject>();
        public readonly List<Shot> results = new List<Shot>();
        const int CollisionMask = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11);
        [Serializable] public sealed class Shot
        {
            public int id, points;
            public string status = "in_flight", target = "", control;
            public float fired_at, impact_at, flight_time, speed_mps, yaw_deg, pitch_deg;
            public Vector3 origin, initial_velocity, contact;
        }
        sealed class Ball
        {
            public GameObject visual;
            public Vector3 position, velocity;
            public float age;
            public int contacts;
            public Shot shot;
            public Ballistics.Parameters settings;
        }
        void Start()
        {
            foreach (var bank in banks) bank.Initialize();
            ApplyPose();
        }
        public void ApplyPose()
        {
            yawPivot.localRotation = Quaternion.Euler(0, yawDeg, 0);
            pitchPivot.localRotation = Quaternion.Euler(-pitchDeg, 0, 0);
        }
        static float KeyAxis(Key positive, Key negative) => (ArenaDriver.Held(positive) ? 1 : 0) - (ArenaDriver.Held(negative) ? 1 : 0);
        void Update()
        {
            if (driver.paused || !Application.isFocused) return;
            desiredYaw = Mathf.Clamp(desiredYaw + KeyAxis(Key.RightArrow, Key.LeftArrow) * 35 * Time.deltaTime, -60, 60);
            desiredPitch = Mathf.Clamp(desiredPitch + KeyAxis(Key.UpArrow, Key.DownArrow) * 28 * Time.deltaTime, 0, 65);
            exitSpeed = Mathf.Clamp(exitSpeed + KeyAxis(Key.RightBracket, Key.LeftBracket) * 3 * Time.deltaTime, 2, 20);
            if (ArenaDriver.Pressed(Key.Enter)) { try { Fire(false); } catch (InvalidOperationException e) { driver.Notify(e.Message); } }
            if (ArenaDriver.Pressed(Key.B)) { AddTrainingAmmo(10); driver.Notify("训练补弹 +10"); }
            if (ArenaDriver.Pressed(Key.F3))
            {
                var modes = new[] { "fixed", "random", "small", "large" };
                OwnBank.SetMode(modes[(Array.IndexOf(modes, OwnBank.round.mode) + 1) % modes.Length]);
                driver.Notify("训练模式：" + OwnBank.ModeName);
            }
        }
        public void Aim(float yaw, float pitch, float speed)
        {
            if (!float.IsFinite(yaw) || !float.IsFinite(pitch) || !float.IsFinite(speed)
                || yaw < -60 || yaw > 60 || pitch < 0 || pitch > 65 || speed < 2 || speed > 20)
                throw new ArgumentException("yaw_deg [-60,60], pitch_deg [0,65], speed_mps [2,20] required");
            desiredYaw = yaw; desiredPitch = pitch; exitSpeed = speed;
        }
        public void AddTrainingAmmo(int amount)
        {
            if (amount < 1 || amount > 1000) throw new ArgumentException("balls must be 1..1000");
            authorized += amount; issued += amount;
        }
        public Shot Fire(bool autonomous)
        {
            if (driver.paused) throw new InvalidOperationException("paused");
            if (Ammo <= 0 || fired >= authorized) throw new InvalidOperationException("no_ammo");
            if (simulationTime - lastFire < .2f) throw new InvalidOperationException("cooldown");
            if (balls.Count >= 32) throw new InvalidOperationException("projectile_limit");
            air.Validate();
            var shot = new Shot { id = ++shotSequence, fired_at = simulationTime, control = autonomous ? "autonomous" : "manual",
                origin = muzzle.position, initial_velocity = muzzle.forward * exitSpeed, speed_mps = exitSpeed, yaw_deg = yawDeg, pitch_deg = pitchDeg };
            results.Add(shot); if (results.Count > 128) results.RemoveAt(0);
            var obj = GetBall(); obj.transform.position = shot.origin; obj.transform.localScale = Vector3.one * air.diameterMeters;
            obj.GetComponentInChildren<TrailRenderer>().Clear(); obj.SetActive(true);
            var settings = JsonUtility.FromJson<Ballistics.Parameters>(JsonUtility.ToJson(air));
            balls.Add(new Ball { visual = obj, position = shot.origin, velocity = shot.initial_velocity, shot = shot, settings = settings });
            fired++; lastFire = simulationTime; lastResult = $"发球 #{shot.id}  ·  {exitSpeed:F1} m/s";
            return shot;
        }
        GameObject GetBall()
        {
            if (pool.Count > 0) return pool.Pop();
            var obj = GameObject.CreatePrimitive(PrimitiveType.Sphere); obj.name = "Ping pong ball";
            Destroy(obj.GetComponent<Collider>()); obj.GetComponent<Renderer>().sharedMaterial = ballMaterial;
            var trace = new GameObject("Observer trajectory"); trace.layer = 12; trace.transform.SetParent(obj.transform, false);
            var trail = trace.AddComponent<TrailRenderer>(); trail.sharedMaterial = trailMaterial; trail.time = .22f;
            trail.startWidth = .007f; trail.endWidth = .001f; trail.minVertexDistance = .015f;
            return obj;
        }
        void FixedUpdate()
        {
            if (driver.paused) return;
            float dt = Time.fixedDeltaTime;
            yawDeg = Mathf.MoveTowards(yawDeg, desiredYaw, 120 * dt);
            pitchDeg = Mathf.MoveTowards(pitchDeg, desiredPitch, 90 * dt); ApplyPose();
            int steps = Mathf.CeilToInt(dt / .002f); float h = dt / steps;
            for (int sub = 0; sub < steps; sub++)
            {
                simulationTime += h;
                foreach (var bank in banks) bank.Advance(h);
                Physics.SyncTransforms();
                for (int i = balls.Count - 1; i >= 0; i--) AdvanceBall(i, h);
            }
            foreach (var ball in balls) ball.visual.transform.position = ball.position;
        }
        void AdvanceBall(int index, float h)
        {
            var b = balls[index]; Vector3 previous = b.position, oldVelocity = b.velocity;
            Ballistics.Step(ref b.position, ref b.velocity, h, b.settings); b.age += h;
            Vector3 displacement = b.position - previous; float length = displacement.magnitude;
            float radius = b.settings.diameterMeters / 2;
            if (length > .000001f && Physics.SphereCast(previous, radius, displacement / length, out var hit, length, CollisionMask, QueryTriggerInteraction.Ignore))
            {
                float fraction = Mathf.Clamp01(hit.distance / length);
                Vector3 impactVelocity = Vector3.Lerp(oldVelocity, b.velocity, fraction);
                if (b.contacts == 0)
                {
                    var face = hit.collider.GetComponent<TargetFace>();
                    int points = 0;
                    string status = face ? face.Judge(side, true, hit.point, impactVelocity, b.shot.control == "autonomous", out points) : "obstacle";
                    b.shot.status = status; b.shot.points = points; b.shot.contact = hit.point;
                    b.shot.impact_at = simulationTime - h * (1 - fraction); b.shot.flight_time = b.age - h * (1 - fraction);
                    b.shot.target = face ? face.bank.side + "_" + face.index : hit.collider.name;
                    lastResult = $"#{b.shot.id}  {status}  +{points}  ·  {b.shot.flight_time:F3}s";
                }
                b.contacts++;
                b.position = previous + displacement.normalized * hit.distance + hit.normal * .0008f;
                b.velocity = Vector3.Reflect(impactVelocity, hit.normal) * .68f;
            }
            if (b.age > 6 || b.contacts >= 4 || b.position.y < -.15f || b.position.magnitude > 20 || b.contacts > 0 && b.velocity.sqrMagnitude < .02f)
            {
                if (b.shot.status == "in_flight") { b.shot.status = "miss"; b.shot.flight_time = b.age; }
                b.visual.SetActive(false); pool.Push(b.visual); balls.RemoveAt(index);
            }
        }
        public void ResetTraining()
        {
            foreach (var b in balls) { b.visual.SetActive(false); pool.Push(b.visual); }
            balls.Clear(); results.Clear(); authorized = issued = 10; fired = 0;
            // Shot IDs stay monotonic across resets so a client's old result cannot alias a new shot.
            simulationTime = 0; lastFire = -1; desiredYaw = yawDeg = 0; desiredPitch = pitchDeg = 12; exitSpeed = 8;
            foreach (var bank in banks) bank.ResetAll(); ApplyPose(); lastResult = "训练已复位";
        }
    }
}
