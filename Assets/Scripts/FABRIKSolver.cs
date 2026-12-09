using System;
using UnityEngine;

namespace UllIK {
    public sealed class FABRIKSolver : IIKSolver {
        public string Name => "FABRIK";
        private Vector2[] work;
        private KinematicChain groupedChain;
        private int groupCount;
        private int[] starts, ends;
        private float[] minLengths, maxLengths;
        private Vector2[] groupPoints;

        // Una R y todas las P consecutivas posteriores comparten orientación.
        // Las P anteriores a la primera R forman un grupo de dirección +X.
        private void PrepareGroups(KinematicChain c) {
            groupedChain=c;
            int n=c.Count;
            starts=new int[n]; ends=new int[n];
            minLengths=new float[n]; maxLengths=new float[n];
            groupPoints=new Vector2[n+1]; groupCount=0;
            for(int i=0;i<n;) {
                int g=groupCount++, end=i+1;
                while(end<n && c.Joints[end].type==JointType.Prismatic) end++;
                starts[g]=i; ends[g]=end;
                for(int k=i;k<end;k++) {
                    var j=c.Joints[k];
                    minLengths[g]+=j.type==JointType.Revolute?j.length:j.min;
                    maxLengths[g]+=j.type==JointType.Revolute?j.length:j.max;
                }
                i=end;
            }
        }

        private void StepMixed(KinematicChain c, Vector2 target) {
            if(groupedChain!=c) PrepareGroups(c);
            for(int g=0;g<groupCount;g++) groupPoints[g]=c.Points[starts[g]];
            groupPoints[groupCount]=target;

            // Efector -> base: proyectar cada grupo sobre su intervalo de longitudes.
            // Se relajan las orientaciones absolutas durante este recorrido.
            for(int g=groupCount-1;g>=0;g--) {
                Vector2 delta=groupPoints[g]-groupPoints[g+1];
                float length=Mathf.Clamp(delta.magnitude,minLengths[g],maxLengths[g]);
                Vector2 dir=KinematicChain.Unit(delta,-KinematicChain.Direction(c.Heading[starts[g]]));
                groupPoints[g]=groupPoints[g+1]+dir*length;
            }

            // Base -> efector: una sola dirección por grupo, con límites relativos.
            groupPoints[0]=Vector2.zero;
            float heading=0f;
            for(int g=0;g<groupCount;g++) {
                int start=starts[g], end=ends[g];
                Vector2 delta=groupPoints[g+1]-groupPoints[g];
                if(c.Joints[start].type==JointType.Revolute) {
                    Vector2 dir=KinematicChain.Unit(delta,KinematicChain.Direction(c.Heading[start]));
                    c.Q[start]=KinematicChain.RestrictAngle(c.Joints[start],Mathf.Atan2(dir.y,dir.x)-heading);
                    heading=KinematicChain.Wrap(heading+c.Q[start]);
                }
                // Si el grupo sólo tiene P al principio de la cadena, heading=0.
                Vector2 axis=KinematicChain.Direction(heading);
                float desired=Mathf.Clamp(Vector2.Dot(delta,axis),minLengths[g],maxLengths[g]);
                float actual=0f;
                for(int k=start;k<end;k++) actual+=c.LengthAt(k);
                float remaining=desired-actual;

                // Recuperar las extensiones individuales conservando sus límites.
                // Sólo se modifica lo necesario; si hay varias P se reparte en orden.
                actual=0f;
                for(int k=start;k<end;k++) {
                    var j=c.Joints[k];
                    if(j.type==JointType.Prismatic) {
                        float old=c.Q[k];
                        c.Q[k]=Mathf.Clamp(old+remaining,j.min,j.max);
                        remaining-=c.Q[k]-old;
                    }
                    actual+=c.LengthAt(k);
                }
                groupPoints[g+1]=groupPoints[g]+axis*actual;
            }
            // Restaurar las posiciones de todas las articulaciones físicas.
            c.Forward();
        }
        public void Step(KinematicChain c, Vector2 target) {
            int n=c.Count;
            // Mantener sin cambios FABRIK original para cadenas exclusivamente R.
            // FreeR no sirve aquí: una cadena R con límites también puede ser false.
            for(int i=0;i<n;i++) {
                if(c.Joints[i].type==JointType.Prismatic) { StepMixed(c,target); return; }
            }
            if(work==null||work.Length!=n+1) work=new Vector2[n+1];
            Array.Copy(c.Points,work,n+1);
            // Primer recorrido original para cadenas R: efector -> base.
            work[n]=target;
            for(int i=n-1;i>=0;i--) {
                var j=c.Joints[i]; Vector2 delta=work[i]-work[i+1];
                float l=j.length;
                work[i]=work[i+1]+KinematicChain.Unit(delta,-KinematicChain.Direction(c.Heading[i]))*l;
            }
            // Segundo recorrido: base -> efector. Proyectar sobre las restricciones
            // al reconstruir. Con R libres equivale a FABRIK clásico (salvo redondeo).
            work[0]=Vector2.zero; float a=0;
            for(int i=0;i<n;i++) {
                var j=c.Joints[i]; Vector2 delta=work[i+1]-work[i];
                Vector2 dir=KinematicChain.Unit(delta,KinematicChain.Direction(c.Heading[i]));
                c.Q[i]=KinematicChain.RestrictAngle(j,Mathf.Atan2(dir.y,dir.x)-a);
                a=KinematicChain.Wrap(a+c.Q[i]);
                work[i+1]=work[i]+KinematicChain.Direction(a)*j.length;
            }
            // Reconstrucción única para que Q, posiciones y orientaciones sean coherentes.
            c.Forward();
        }
    }
}
