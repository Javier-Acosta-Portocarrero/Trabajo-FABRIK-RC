using System;
using UnityEngine;

namespace UllIK {
    public sealed class FABRIKSolver : IIKSolver {
        public string Name => "FABRIK";
        private Vector2[] work;
        public void Step(KinematicChain c, Vector2 target) {
            int n=c.Count;
            if(work==null||work.Length!=n+1) work=new Vector2[n+1];
            Array.Copy(c.Points,work,n+1);
            // Primer recorrido: efector -> base. Para P se relaja su eje temporalmente,
            // pero se acota su longitud. La reconstrucción aplica el eje real.
            work[n]=target;
            for(int i=n-1;i>=0;i--) {
                var j=c.Joints[i]; Vector2 delta=work[i]-work[i+1];
                float l=j.type==JointType.Revolute?j.length:Mathf.Clamp(delta.magnitude,j.min,j.max);
                work[i]=work[i+1]+KinematicChain.Unit(delta,-KinematicChain.Direction(c.Heading[i]))*l;
            }
            // Segundo recorrido: base -> efector. Proyectar sobre las restricciones
            // al reconstruir. Con R libres equivale a FABRIK clásico (salvo redondeo).
            work[0]=Vector2.zero; float a=0;
            for(int i=0;i<n;i++) {
                var j=c.Joints[i]; Vector2 delta=work[i+1]-work[i];
                if(j.type==JointType.Revolute) {
                    Vector2 dir=KinematicChain.Unit(delta,KinematicChain.Direction(c.Heading[i]));
                    c.Q[i]=KinematicChain.RestrictAngle(j,Mathf.Atan2(dir.y,dir.x)-a);
                    a=KinematicChain.Wrap(a+c.Q[i]);
                    work[i+1]=work[i]+KinematicChain.Direction(a)*j.length;
                } else {
                    Vector2 axis=KinematicChain.Direction(a);
                    c.Q[i]=Mathf.Clamp(Vector2.Dot(delta,axis),j.min,j.max);
                    work[i+1]=work[i]+axis*c.Q[i];
                }
            }
            // Reconstrucción única para que Q, posiciones y orientaciones sean coherentes.
            c.Forward();
        }
    }
}
