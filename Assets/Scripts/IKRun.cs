using System;
using UnityEngine;
using Stopwatch = System.Diagnostics.Stopwatch;

namespace UllIK {
  public interface IIKSolver {
    string Name { get; }
    void Step(KinematicChain chain, Vector2 target);
  }

  public enum ReachPolicy {
    Native,
    SharedRadial,
    IterativeOnly
  }

  public enum RunStatus {
    Running,
    Converged,
    RadialOptimum,
    Stalled,
    IterationLimit,
    Invalid
  }

  public sealed class IKRun {
    public readonly KinematicChain Chain;
    public readonly IIKSolver Solver;
    public readonly Vector2 Target;
    public readonly float Tolerance;
    public readonly int MaxIterations;
    public readonly ReachPolicy Policy;
    public RunStatus Status { get; private set; }
    public int Iterations { get; private set; }
    public int Shortcuts { get; private set; }
    public float Error { get; private set; }
    public long Ticks { get; private set; }

    public double Milliseconds => Ticks * 1000.0 / Stopwatch.Frequency;
    public bool Done => Status != RunStatus.Running;
    public bool Success => Error <= Tolerance &&
        Chain.GeometryViolation() <= Mathf.Max(1e-5f, Chain.Reach * 1e-5f);

    private int quiet;

    public IKRun(KinematicChain c, IIKSolver s, Vector2 target,
                 float tolerance, int maxIterations, ReachPolicy policy) {
      Chain = c;
      Solver = s;
      Target = target;
      Tolerance = Mathf.Max(1e-7f, tolerance);
      MaxIterations = Mathf.Max(1, maxIterations);
      Policy = policy;
      Error = c.Error(target);
      Status = !KinematicChain.Finite(Error)
          ? RunStatus.Invalid
          : (Error <= Tolerance ? RunStatus.Converged : RunStatus.Running);
    }

    private bool UseShortcut() {
      if (Policy == ReachPolicy.SharedRadial) {
        return Chain.Outside(Target);
      }
      return Policy == ReachPolicy.Native && Solver is FABRIKSolver &&
             Chain.FreeR && Target.magnitude > Chain.Reach;
    }

    public void Advance() {
      if (Done) {
        return;
      }
      long t = Stopwatch.GetTimestamp();

      // La solución radial no se contabiliza como una iteración.
      if (Iterations == 0 && UseShortcut()) {
        Chain.RadialOptimum(Target);
        Shortcuts++;
        Error = Chain.Error(Target);
        Status = Error <= Tolerance ? RunStatus.Converged : RunStatus.RadialOptimum;
      } else {
        float before = Error;
        Solver.Step(Chain, Target);
        Iterations++;
        Error = Chain.Error(Target);
        // Comprobamos los criterios de parada.
        if (!KinematicChain.Finite(Error)) {
          Status = RunStatus.Invalid;
        } else if (Error <= Tolerance) {
          Status = RunStatus.Converged;
        } else if (Iterations >= MaxIterations) {
          Status = RunStatus.IterationLimit;
        } else if (Solver is CCDSolver ccd) {
          if (!ccd.HuboCambio) {
            Status = RunStatus.Stalled;
          }
        } else {
          quiet = Mathf.Abs(before - Error) <= Mathf.Max(1e-8f, 1e-7f * Chain.Reach)
              ? quiet + 1 : 0;
          if (quiet >= 20) {
            Status = RunStatus.Stalled;
          }
        }
      }
      Ticks += Stopwatch.GetTimestamp() - t;
    }

    public void Finish(Action<IKRun> afterStep = null) {
      while (!Done) {
        Advance();
        if (afterStep != null) {
          afterStep(this);
        }
      }
    }
  }
}