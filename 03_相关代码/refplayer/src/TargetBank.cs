using System;
using UnityEngine;

namespace RoboMini
{
    [Serializable]
    public sealed class TargetRound
    {
        public string mode = "fixed";
        public bool[] completed = new bool[5];
        public int active, hits;
        public float elapsed, sinceSwitch, angleRad;
        public float a = .9f, omega = 1.95f;
        System.Random random = new System.Random(2027);
        public bool Complete => hits == 5;
        public void Reset(string nextMode, int seed)
        {
            if (nextMode != "fixed" && nextMode != "random" && nextMode != "small" && nextMode != "large")
                throw new ArgumentException("mode must be fixed, random, small or large");
            mode = nextMode; random = new System.Random(seed); completed = new bool[5];
            hits = 0; elapsed = sinceSwitch = angleRad = 0; active = 0;
            a = .780f + (float)random.NextDouble() * (1.045f - .780f);
            omega = 1.884f + (float)random.NextDouble() * (2 - 1.884f);
        }
        public void Advance(float dt)
        {
            if (Complete || dt <= 0) return;
            elapsed += dt; sinceSwitch += dt;
            angleRad = mode == "small" ? Mathf.PI / 3 * elapsed : mode == "large"
                ? a / omega * (1 - Mathf.Cos(omega * elapsed)) + (2.090f - a) * elapsed : 0;
        }
        public int Hit(int index, bool autonomous)
        {
            if (index < 0 || index >= 5 || index != active || completed[index]) return 0;
            completed[index] = true; hits++;
            int points = mode == "fixed" ? 15 : mode == "random" ? 20 : mode == "small" ? 25 : 30;
            active = -1; // The external referee selects the next target.
            return points * (autonomous ? 2 : 1);
        }
    }
    public sealed class TargetBank : MonoBehaviour
    {
        public string side;
        public Transform rotor;
        public Vector3 axis;
        public TargetFace[] faces;
        public Material litMaterial, offMaterial;
        public TargetRound round = new TargetRound();
        public int score, roundsCompleted;
        public bool fixedCompleted, randomCompleted;
        Quaternion rest;
        bool initialized;
        public string ModeName => round.mode == "fixed" ? "固定靶" : round.mode == "random" ? "随机固定靶" : round.mode == "small" ? "小能量机关" : "大能量机关";
        public void Initialize()
        {
            if (initialized) return;
            initialized = true; rest = rotor.localRotation; ResetAll();
        }
        public void ResetAll()
        {
            score = roundsCompleted = 0; fixedCompleted = randomCompleted = false; SetMode("fixed");
        }
        public void SetMode(string mode)
        {
            round.Reset(mode, 2027 + roundsCompleted + (side == "red" ? 10 : 0));
            rotor.localRotation = rest; RefreshLights();
        }
        public void SyncReferee(int pending, int[] lights, float bigA, float bigOmega)
        {
            // Completed lamps must be backed by this player's actual first-contact hits.
            if (lights != null && lights.Length == 5)
                for (int i = 0; i < lights.Length; i++)
                    if ((lights[i] == 2) != round.completed[i])
                        throw new InvalidOperationException("referee/physical hit state mismatch on "+i);
            if (pending >= 0 && round.completed[pending]) throw new InvalidOperationException("already hit");
            if (pending >= -1 && pending != round.active) {
                round.active = pending;
                round.sinceSwitch = 0;
                RefreshLights();
            }
            if (bigA > 0) round.a = bigA;
            if (bigOmega > 0) round.omega = bigOmega;
        }
        public void Advance(float dt)
        {
            Initialize();
            if (round.Complete) return;
            int old = round.active; round.Advance(dt);
            rotor.localRotation = rest * Quaternion.AngleAxis(round.angleRad * Mathf.Rad2Deg, axis);
            if (old != round.active) RefreshLights();
        }
        public int Hit(int index, bool autonomous)
        {
            int points = round.Hit(index, autonomous); score += points;
            if (points > 0 && round.Complete)
            {
                roundsCompleted++;
                if (round.mode == "fixed") fixedCompleted = true;
                if (round.mode == "random") randomCompleted = true;
            }
            RefreshLights(); return points;
        }
        void RefreshLights()
        {
            foreach (var face in faces) face.SetLights(face.index == round.active, round.completed[face.index]);
        }
    }
}
