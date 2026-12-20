using UnityEngine;

namespace RoboMini
{
    public sealed class TargetFace : MonoBehaviour
    {
        public TargetBank bank;
        public int index;
        public Transform faceFrame;
        public Renderer[] leds;
        public bool[] lateral;
        // Training boundary inferred from the inner LED ends; not an official handbook dimension.
        public Vector2 effectiveSize = new Vector2(.055f, .055f);
        public bool Contains(Vector3 contact, Vector3 incoming)
        {
            var p = faceFrame.InverseTransformPoint(contact);
            return Vector3.Dot(incoming, faceFrame.forward) < -.01f && Mathf.Abs(p.z) < .008f
                && Mathf.Abs(p.x) <= effectiveSize.x / 2 && Mathf.Abs(p.y) <= effectiveSize.y / 2;
        }
        public string Judge(string shootingSide, bool firstContact, Vector3 contact, Vector3 incoming, bool autonomous, out int points)
        {
            points = 0;
            if (!firstContact) return "bounce";
            if (bank.side != shootingSide) return "opponent";
            if (!Contains(contact, incoming)) return "outside_effective_area";
            if (bank.round.completed[index]) return "already_activated";
            if (bank.round.active != index) return "inactive_target";
            points = bank.Hit(index, autonomous);
            return points > 0 ? "hit" : "inactive_target";
        }
        public void SetLights(bool active, bool completed)
        {
            for (int i = 0; i < leds.Length; i++)
                leds[i].sharedMaterial = (active || completed && lateral[i]) ? bank.litMaterial : bank.offMaterial;
        }
    }
}
