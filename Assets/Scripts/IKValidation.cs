using System;
using System.Text;
using UnityEngine;

namespace UllIK {
  public static class IKValidation {
    private static void Check(StringBuilder log, string name, Func<bool> test) {
      try {
        log.AppendLine((test() ? "PASS " : "FAIL ") + name);
      } catch (Exception e) {
        log.AppendLine("FAIL " + name + ": " + e.Message);
      }
    }

    private static IKRun Solve(JointConfig[] j, IIKSolver s, Vector2 t,
                               ReachPolicy p = ReachPolicy.IterativeOnly) {
      var c = new KinematicChain(j);
      var r = new IKRun(c, s, t, 0.0005f, 500, p);
      r.Finish();
      return r;
    }

    public static string Run() {
      var log = new StringBuilder();
      foreach (IIKSolver solver in new IIKSolver[] { new FABRIKSolver(), new CCDSolver() }) {
        var s = solver;

        // Caso con solución analítica conocida.
        Check(log, s.Name + " R-R objetivo analítico (1,0)", () => {
          var r = Solve(new[] { JointConfig.R(1, 25), JointConfig.R(1, 60) },
                        s, new Vector2(1, 0));
          return r.Success && Mathf.Abs(Mathf.Cos(r.Chain.Q[1]) + 0.5f) < 0.002f;
        });

        Check(log, s.Name + " objetivo inicial, cero iteraciones", () => {
          var j = new[] { JointConfig.R(1, 25), JointConfig.R(1, 60) };
          var c = new KinematicChain(j);
          return Solve(j, s, c.Points[c.Count]).Iterations == 0;
        });

        Check(log, s.Name + " óptimo radial exterior e interior", () => {
          var j = new[] { JointConfig.R(3, 10), JointConfig.R(1, 20) };
          var a = Solve(j, s, new Vector2(5, 0), ReachPolicy.SharedRadial);
          var b = Solve(j, s, new Vector2(1, 0), ReachPolicy.SharedRadial);
          return Mathf.Abs(a.Error - 1) < 1e-4f &&
                 Mathf.Abs(b.Error - 1) < 1e-4f &&
                 a.Chain.GeometryViolation() < 1e-5f &&
                 b.Chain.GeometryViolation() < 1e-5f;
        });

        Check(log, s.Name + " coincidencia de puntos, finitud", () => {
          var r = Solve(new[] { JointConfig.R(1, 0), JointConfig.R(1, 0) },
                        s, new Vector2(1, 0));
          return KinematicChain.Finite(r.Error) &&
                 r.Chain.GeometryViolation() < 1e-5f;
        });

        Check(log, s.Name + " P eje fijo, longitud y límites", () => {
          var r = Solve(new[] { JointConfig.P(0.5f, 0, 2) }, s, new Vector2(1.5f, 0));
          var b = Solve(new[] { JointConfig.P(0.5f, 0, 2) }, s, new Vector2(3, 1));
          return r.Success &&
                 Mathf.Abs(b.Chain.Q[0] - 2) < 1e-4f &&
                 b.Chain.GeometryViolation() < 1e-5f;
        });

        Check(log, s.Name + " límites R y eje P en cadena mixta", () => {
          var j = new[] {
            JointConfig.R(1, 15, true, -30, 30),
            JointConfig.P(0, 0, 2),
            JointConfig.R(1, 20, true, -45, 45)
          };
          var r = Solve(j, s, new Vector2(-1, 4));
          return r.Chain.GeometryViolation() < 1e-5f &&
                 KinematicChain.Finite(r.Error);
        });

        Check(log, s.Name + " determinismo", () => {
          var j = new[] {
            JointConfig.R(1, 15),
            JointConfig.R(1, 55),
            JointConfig.R(1, -45)
          };
          var a = Solve(j, s, new Vector2(1, 1));
          var b = Solve(j, s, new Vector2(1, 1));
          return a.Error == b.Error && a.Iterations == b.Iterations;
        });
      }

      // Comprobamos los resultados obtenidos en la práctica.
      Check(log, "CCD práctica: objetivo (5,5) y tres iteraciones", () => {
        var j = new[] {
          JointConfig.P(1, 0, 3),
          JointConfig.R(2, 90),
          JointConfig.P(3, 2, 6),
          JointConfig.R(1, 10, true, -45, 45),
          JointConfig.R(1, 10)
        };
        var r = new IKRun(new KinematicChain(j), new CCDSolver(),
                          new Vector2(5, 5), 0.01f, 500, ReachPolicy.IterativeOnly);
        r.Finish();
        return r.Success && r.Iterations == 3 &&
               Mathf.Abs(r.Error - 0.001876f) < 0.00005f;
      });

      Check(log, "CCD práctica: objetivo (10,0) y tres iteraciones", () => {
        var j = new[] {
          JointConfig.P(1, 0, 3),
          JointConfig.R(2, 90),
          JointConfig.P(3, 2, 6),
          JointConfig.R(1, 10, true, -45, 45),
          JointConfig.R(1, 10)
        };
        var r = new IKRun(new KinematicChain(j), new CCDSolver(),
                          new Vector2(10, 0), 0.01f, 500, ReachPolicy.IterativeOnly);
        r.Finish();
        return r.Success && r.Iterations == 3 &&
               Mathf.Abs(r.Error - 0.004069f) < 0.00005f;
      });

      Check(log, "FABRIK agrupado: práctica (5,5)", () => {
        var j = new[] {
          JointConfig.P(1, 0, 3),
          JointConfig.R(2, 90),
          JointConfig.P(3, 2, 6),
          JointConfig.R(1, 10, true, -45, 45),
          JointConfig.R(1, 10)
        };
        var r = Solve(j, new FABRIKSolver(), new Vector2(5, 5));
        return r.Success && r.Chain.GeometryViolation() < 1e-5f;
      });

      Check(log, "FABRIK agrupado: práctica (10,0)", () => {
        var j = new[] {
          JointConfig.P(1, 0, 3),
          JointConfig.R(2, 90),
          JointConfig.P(3, 2, 6),
          JointConfig.R(1, 10, true, -45, 45),
          JointConfig.R(1, 10)
        };
        var r = Solve(j, new FABRIKSolver(), new Vector2(10, 0));
        return r.Success && r.Chain.GeometryViolation() < 1e-5f;
      });

      Check(log, "FABRIK agrupado: P consecutivas y límites", () => {
        var j = new[] {
          JointConfig.P(0.5f, 0, 1),
          JointConfig.P(0.5f, 0, 1),
          JointConfig.R(1, 0),
          JointConfig.P(0, 0, 1),
          JointConfig.P(0, 0, 1)
        };
        var r = Solve(j, new FABRIKSolver(), new Vector2(4, 0));
        return r.Success && r.Chain.GeometryViolation() < 1e-5f;
      });
      return log.ToString();
    }
  }
}