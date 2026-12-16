using System;
using System.Collections.Generic;
using UnityEngine;

namespace UllIK {
  public sealed class KinematicChain {
    public readonly JointConfig[] Joints;
    public readonly float[] Q;
    public readonly Vector2[] Points;
    public readonly float[] Heading;

    public int Count => Joints.Length;
    public bool FreeR { get; private set; }
    public float Reach { get; private set; }
    public float InnerRadius { get; private set; }

    public KinematicChain(IList<JointConfig> specs) {
      if (specs == null || specs.Count < 1) {
        throw new ArgumentException("Se necesita al menos una articulación.");
      }
      Joints = new JointConfig[specs.Count];
      Q = new float[specs.Count];
      Points = new Vector2[specs.Count + 1];
      Heading = new float[specs.Count];
      FreeR = true;
      float longest = 0;

      // Calculamos el alcance máximo y comprobamos las articulaciones.
      for (int i = 0; i < Count; i++) {
        if (specs[i] == null) {
          throw new ArgumentException("Articulación nula.");
        }
        var j = specs[i].Copy();
        Joints[i] = j;
        if (!Finite(j.initial) || !Finite(j.length) ||
            !Finite(j.min) || !Finite(j.max)) {
          throw new ArgumentException("Valores no finitos.");
        }
        if (j.type == JointType.Revolute) {
          if (j.length <= 0 ||
              (j.limited && (j.min < -180 || j.max > 180 || j.min > j.max))) {
            throw new ArgumentException(
                "R: longitud positiva y límites ordenados entre -180 y 180.");
          }
          Reach += j.length;
          longest = Mathf.Max(longest, j.length);
          FreeR &= !j.limited;
        } else {
          if (j.min < 0 || j.max < j.min) {
            throw new ArgumentException("P: 0 <= min <= max.");
          }
          Reach += j.max;
          FreeR = false;
        }
      }
      if (!Finite(Reach) || Reach <= 0) {
        throw new ArgumentException("Alcance total no válido.");
      }
      InnerRadius = FreeR ? Mathf.Max(0, 2 * longest - Reach) : 0;
      Reset();
    }

    public void Reset() {
      for (int i = 0; i < Count; i++) {
        var j = Joints[i];
        Q[i] = j.type == JointType.Revolute
            ? RestrictAngle(j, j.initial * Mathf.Deg2Rad)
            : Mathf.Clamp(j.initial, j.min, j.max);
      }
      Forward();
    }

    // Cinemática directa de la cadena.
    public void Forward() {
      Points[0] = Vector2.zero;
      float a = 0;
      for (int i = 0; i < Count; i++) {
        var j = Joints[i];
        if (j.type == JointType.Revolute) {
          a = Wrap(a + Q[i]);
        }
        Heading[i] = a;
        Points[i + 1] = Points[i] + Direction(a) *
            (j.type == JointType.Revolute ? j.length : Q[i]);
      }
    }

    public float Error(Vector2 target) {
      return Vector2.Distance(Points[Count], target);
    }

    public float LengthAt(int i) {
      return Joints[i].type == JointType.Revolute ? Joints[i].length : Q[i];
    }

    public static bool Finite(float v) {
      return !float.IsNaN(v) && !float.IsInfinity(v);
    }

    public static Vector2 Direction(float a) {
      return new Vector2(Mathf.Cos(a), Mathf.Sin(a));
    }

    public static float Wrap(float a) {
      return Mathf.Repeat(a + Mathf.PI, 2 * Mathf.PI) - Mathf.PI;
    }

    public static float Cross(Vector2 a, Vector2 b) {
      return a.x * b.y - a.y * b.x;
    }

    public static Vector2 Unit(Vector2 v, Vector2 fallback) {
      float m = v.magnitude;
      return m > 1e-8f ? v / m : fallback;
    }

    public static float RestrictAngle(JointConfig j, float desired) {
      float a = Wrap(desired);
      if (!j.limited) {
        return a;
      }
      float lo = j.min * Mathf.Deg2Rad;
      float hi = j.max * Mathf.Deg2Rad;
      if (a >= lo && a <= hi) {
        return a;
      }
      // Escogemos el límite angular más próximo.
      return Mathf.Cos(a - lo) >= Mathf.Cos(a - hi) ? lo : hi;
    }

    // Comprobamos que se respetan las longitudes y restricciones de la cadena.
    public float GeometryViolation() {
      float v = Points[0].magnitude;
      float a = 0;
      for (int i = 0; i < Count; i++) {
        var j = Joints[i];
        float q = Q[i];
        if (!Finite(q) || !Finite(Points[i + 1].x) || !Finite(Points[i + 1].y)) {
          return float.PositiveInfinity;
        }
        if (j.type == JointType.Revolute) {
          if (j.limited && (q < j.min * Mathf.Deg2Rad - 1e-5f ||
                            q > j.max * Mathf.Deg2Rad + 1e-5f)) {
            return float.PositiveInfinity;
          }
          a = Wrap(a + q);
        } else if (q < j.min - 1e-5f || q > j.max + 1e-5f) {
          return float.PositiveInfinity;
        }
        v = Mathf.Max(v, ((Points[i + 1] - Points[i]) -
                        Direction(a) * LengthAt(i)).magnitude);
      }
      return v;
    }

    public bool Outside(Vector2 target) {
      return FreeR &&
             (target.magnitude > Reach || target.magnitude < InnerRadius);
    }

    public float BestResidual(Vector2 target) {
      return FreeR
          ? Mathf.Max(0, Mathf.Max(target.magnitude - Reach,
                                  InnerRadius - target.magnitude))
          : float.NaN;
    }

    // Solución directa para objetivos fuera del alcance de una cadena R libre.
    public void RadialOptimum(Vector2 target) {
      Vector2 dir = Unit(target, Direction(Heading[0]));
      float a = Mathf.Atan2(dir.y, dir.x);
      bool inner = target.magnitude < InnerRadius;
      int largest = 0;
      for (int i = 1; i < Count; i++) {
        if (Joints[i].length > Joints[largest].length) {
          largest = i;
        }
      }
      float prev = 0;
      for (int i = 0; i < Count; i++) {
        float h = a + (inner && i != largest ? Mathf.PI : 0);
        Q[i] = Wrap(h - prev);
        prev = h;
      }
      Forward();
    }
  }
}