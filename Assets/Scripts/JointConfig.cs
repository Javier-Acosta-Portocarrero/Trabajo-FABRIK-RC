using System;
using UnityEngine;

namespace UllIK {
  public enum JointType {
    Revolute,
    Prismatic
  }

  [Serializable]
  public class JointConfig {
    public JointType type = JointType.Revolute;

    [Min(0.0001f)]
    public float length = 1f;

    // Ángulo inicial en R y extensión inicial en P.
    public float initial = 25f;
    public bool limited = false;
    public float min = -180f;
    public float max = 180f;

    public static JointConfig R(float length, float angle, bool limited = false,
                                float min = -180f, float max = 180f) {
      return new JointConfig {
        type = JointType.Revolute,
        length = length,
        initial = angle,
        limited = limited,
        min = min,
        max = max
      };
    }

    public static JointConfig P(float initial, float min, float max) {
      return new JointConfig {
        type = JointType.Prismatic,
        initial = initial,
        limited = true,
        min = min,
        max = max
      };
    }

    public JointConfig Copy() {
      return (JointConfig)MemberwiseClone();
    }
  }
}