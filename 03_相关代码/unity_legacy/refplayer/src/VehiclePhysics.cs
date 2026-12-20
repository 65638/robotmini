using UnityEngine;

namespace RoboMini
{
    [RequireComponent(typeof(Rigidbody))]
    public sealed class VehiclePhysics : MonoBehaviour
    {
        public WheelCollider[] wheels;
        public float massKg = 5, cruiseSpeed = .5f, boostSpeed = .85f, turnRate = 1.5f;
        public Vector3 command;
        public bool boost, brake;
        public Rigidbody Body { get; private set; }
        public int GroundedWheels { get; private set; }
        void Awake()
        {
            Body = GetComponent<Rigidbody>(); Body.mass = massKg;
            Physics.IgnoreLayerCollision(9, 10, true); Physics.IgnoreLayerCollision(10, 10, true);
            Time.fixedDeltaTime = .01f;
            foreach (var wheel in wheels) { wheel.wheelDampingRate = .005f; wheel.ConfigureVehicleSubsteps(5, 12, 15); }
        }
        void FixedUpdate()
        {
            GroundedWheels = 0;
            Vector3 drive = Vector3.ClampMagnitude(new Vector3(command.x, 0, command.z), 1) * (boost ? boostSpeed : cruiseSpeed);
            foreach (var wheel in wheels)
            {
                Vector3 local = transform.InverseTransformPoint(wheel.transform.position);
                Vector3 desired = drive + Vector3.Cross(Vector3.up * command.y * turnRate, local);
                float speed = desired.magnitude;
                float steer = speed > .005f ? Mathf.Atan2(desired.x, desired.z) * Mathf.Rad2Deg : wheel.steerAngle;
                if (steer > 90) { steer -= 180; speed = -speed; }
                if (steer < -90) { steer += 180; speed = -speed; }
                wheel.steerAngle = Mathf.MoveTowardsAngle(wheel.steerAngle, steer, 540 * Time.fixedDeltaTime);
                float targetRpm = speed * 60 / (2 * Mathf.PI * wheel.radius);
                wheel.motorTorque = brake ? 0 : Mathf.Clamp((targetRpm - wheel.rpm) * .004f, -.4f, .4f);
                wheel.brakeTorque = brake || desired.sqrMagnitude < .0001f ? .65f : 0;
                if (wheel.isGrounded) GroundedWheels++;
            }
        }
        public void ResetPose(Vector3 position, Quaternion rotation)
        {
            Body.position = position; Body.rotation = rotation;
            Body.linearVelocity = Vector3.zero; Body.angularVelocity = Vector3.zero;
            command = Vector3.zero; brake = true;
            Physics.SyncTransforms();
        }
    }
}
