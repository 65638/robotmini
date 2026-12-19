using System;
using UnityEngine;

namespace RoboMini
{
    /// <summary>SI-unit free flight; collision detection and response belong to the caller.</summary>
    public static class Ballistics
    {
        [Serializable]
        public sealed class Parameters
        {
            public float massKg = .0027f;
            public float diameterMeters = .04f;
            public float airDensity = 1.225f;
            public float dragCoefficient = .47f;
            public Vector3 windVelocity = Vector3.zero;
            public Vector3 gravity = new Vector3(0, -9.81f, 0);
            public float maxStepSeconds = .002f;

            /// <summary>k in a = gravity - k |v - wind| (v - wind), measured in 1/m.</summary>
            public float DragFactor => (float)(.125 * Math.PI * airDensity * dragCoefficient * diameterMeters * diameterMeters / massKg);

            public void Validate()
            {
                Positive(massKg, nameof(massKg));
                Positive(diameterMeters, nameof(diameterMeters));
                Positive(maxStepSeconds, nameof(maxStepSeconds));
                NonNegative(airDensity, nameof(airDensity));
                NonNegative(dragCoefficient, nameof(dragCoefficient));
                Finite(windVelocity, nameof(windVelocity));
                Finite(gravity, nameof(gravity));
            }
        }

        public static Vector3 Acceleration(Vector3 velocity, Parameters settings)
        {
            if (settings == null) throw new ArgumentNullException(nameof(settings));
            settings.Validate();
            Finite(velocity, nameof(velocity));
            return AccelerationUnchecked(velocity, settings, settings.DragFactor);
        }

        /// <summary>Advance by dt using RK4 intervals no larger than maxStepSeconds.</summary>
        public static void Step(ref Vector3 position, ref Vector3 velocity, float dt, Parameters settings)
        {
            if (settings == null) throw new ArgumentNullException(nameof(settings));
            settings.Validate();
            Finite(position, nameof(position));
            Finite(velocity, nameof(velocity));
            NonNegative(dt, nameof(dt));
            if (dt == 0) return;
            double count = Math.Ceiling((double)dt / settings.maxStepSeconds);
            if (count > int.MaxValue) throw new ArgumentOutOfRangeException(nameof(dt), "Too many integration intervals");
            int steps = (int)count;
            float h = dt / steps;
            float half = .5f * h, sixth = h / 6;
            float drag = settings.DragFactor;
            for (int i = 0; i < steps; i++)
            {
                Vector3 a1 = AccelerationUnchecked(velocity, settings, drag);
                Vector3 v2 = velocity + half * a1;
                Vector3 a2 = AccelerationUnchecked(v2, settings, drag);
                Vector3 v3 = velocity + half * a2;
                Vector3 a3 = AccelerationUnchecked(v3, settings, drag);
                Vector3 v4 = velocity + h * a3;
                Vector3 a4 = AccelerationUnchecked(v4, settings, drag);
                position += sixth * (velocity + 2 * v2 + 2 * v3 + v4);
                velocity += sixth * (a1 + 2 * a2 + 2 * a3 + a4);
            }
        }

        static Vector3 AccelerationUnchecked(Vector3 velocity, Parameters settings, float drag)
        {
            Vector3 relativeAirVelocity = velocity - settings.windVelocity;
            return settings.gravity - drag * relativeAirVelocity.magnitude * relativeAirVelocity;
        }

        static void Positive(float value, string name)
        {
            if (float.IsNaN(value) || float.IsInfinity(value) || value <= 0)
                throw new ArgumentOutOfRangeException(name, "Must be finite and positive");
        }

        static void NonNegative(float value, string name)
        {
            if (float.IsNaN(value) || float.IsInfinity(value) || value < 0)
                throw new ArgumentOutOfRangeException(name, "Must be finite and non-negative");
        }

        static void Finite(Vector3 value, string name)
        {
            if (float.IsNaN(value.x) || float.IsInfinity(value.x) ||
                float.IsNaN(value.y) || float.IsInfinity(value.y) ||
                float.IsNaN(value.z) || float.IsInfinity(value.z))
                throw new ArgumentOutOfRangeException(name, "Must contain finite coordinates");
        }
    }
}
