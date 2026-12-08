using System;
using System.Collections.Generic;
using UnityEngine;

namespace UllIK {
    // Traducción del CCD de ccdp3.py, sin la visualización de Matplotlib.
    // Una llamada a Step corresponde a una vuelta del bucle de resolver().
    public sealed class CCDSolver : IIKSolver {
        public string Name => "CCD";
        public bool HuboCambio { get; private set; }
        private KinematicChain cadena;
        private double[] th, a;
        private char[] tipoArticulacion;
        private double[,] limites;
        private const double DosPi = 2.0 * Math.PI;
        private const double EpsCambio = 1e-12;

        public static double normalizar_angulo(double angulo, string rango = "-pi_pi") {
            if (rango == "0_2pi") return ((angulo % DosPi) + DosPi) % DosPi;
            if (rango == "-pi_pi") return (((angulo + Math.PI) % DosPi) + DosPi) % DosPi - Math.PI;
            throw new ArgumentException("Rango angular incorrecto.");
        }
        public static double giro_corto(double angulo) {
            return Math.Atan2(Math.Sin(angulo), Math.Cos(angulo));
        }
        public static double limitar_rotacion(double actual, double giro, double minimo, double maximo) {
            double deseado = actual + giro;
            var opciones = new List<double> { minimo, maximo };
            double k_min = Math.Ceiling((minimo - deseado) / DosPi - 1e-12);
            double k_max = Math.Floor((maximo - deseado) / DosPi + 1e-12);
            if (k_min <= k_max) {
                double k = Math.Min(Math.Max(Math.Round((actual - deseado) / DosPi), k_min), k_max);
                opciones.Add(Math.Max(minimo, Math.Min(deseado + DosPi * k, maximo)));
            }
            // min(opciones, key=(error de orientación, desplazamiento angular)).
            double mejor = opciones[0];
            foreach (double x in opciones) {
                double e = Math.Abs(giro_corto(x - deseado));
                double eMejor = Math.Abs(giro_corto(mejor - deseado));
                if (e < eMejor || (e == eMejor && Math.Abs(x - actual) < Math.Abs(mejor - actual))) mejor = x;
            }
            return mejor;
        }
        public static double[,] matriz_T(double d, double theta, double longitud, double alpha) {
            return new double[,] {
                {Math.Cos(theta), -Math.Sin(theta)*Math.Cos(alpha), Math.Sin(theta)*Math.Sin(alpha), longitud*Math.Cos(theta)},
                {Math.Sin(theta), Math.Cos(theta)*Math.Cos(alpha), -Math.Cos(theta)*Math.Sin(alpha), longitud*Math.Sin(theta)},
                {0, Math.Sin(alpha), Math.Cos(alpha), d},
                {0, 0, 0, 1}
            };
        }
        private static double[,] producto(double[,] A, double[,] B) {
            var C = new double[4,4];
            for (int i=0; i<4; i++)
                for (int j=0; j<4; j++)
                    for (int k=0; k<4; k++) C[i,j] += A[i,k]*B[k,j];
            return C;
        }
        public static double[,] cin_dir(double[] th, double[] a) {
            var T = new double[4,4];
            for (int i=0; i<4; i++) T[i,i]=1;
            var O = new double[th.Length+1,2];
            for (int i=0; i<th.Length; i++) {
                T = producto(T, matriz_T(0, th[i], a[i], 0));
                // T * [0,0,0,1]: última columna de la matriz homogénea.
                O[i+1,0] = T[0,3]; O[i+1,1] = T[1,3];
            }
            return O;
        }
        private void Inicializar(KinematicChain c) {
            cadena=c;
            int n=c.Count;
            th=new double[n]; a=new double[n]; tipoArticulacion=new char[n]; limites=new double[n,2];
            for(int i=0;i<n;i++) {
                var j=c.Joints[i];
                if(j.type==JointType.Revolute) {
                    tipoArticulacion[i]='r'; a[i]=j.length;
                    // Q contiene la postura actual (también permite warm start).
                    th[i]=c.Q[i];
                    limites[i,0]=(j.limited?j.min:-180)*Math.PI/180.0;
                    limites[i,1]=(j.limited?j.max:180)*Math.PI/180.0;
                    th[i]=limitar_rotacion(th[i],0,limites[i,0],limites[i,1]);
                } else {
                    tipoArticulacion[i]='p'; th[i]=0; // igual que la práctica y el modelo plano de Unity
                    limites[i,0]=j.min; limites[i,1]=j.max;
                    a[i]=Math.Max(j.min,Math.Min(c.Q[i],j.max));
                }
            }
        }
        public void Step(KinematicChain c, Vector2 objetivo) {
            if(cadena!=c) Inicializar(c);
            int n=th.Length;
            // Cinemática directa inicial: los orígenes anteriores a cada
            // articulación no cambian al recorrer la cadena de extremo a base.
            double[,] O=cin_dir(th,a);
            double ex=O[n,0], ey=O[n,1];
            // Orientaciones acumuladas iniciales (equivalentes a sum(th[:i+1])).
            // Las articulaciones posteriores no modifican estos ejes.
            var orientaciones=new double[n];
            double wInicial=0;
            for(int i=0;i<n;i++) {
                wInicial+=th[i];
                orientaciones[i]=wInicial;
            }
            bool hubo_cambio=false;
            for(int i=n-1;i>=0;i--) {
                double ox=O[i,0], oy=O[i,1];
                double minimo=limites[i,0], maximo=limites[i,1];
                if(tipoArticulacion[i]=='r') {
                    double v1x=ex-ox, v1y=ey-oy;
                    double v2x=objetivo.x-ox, v2y=objetivo.y-oy;
                    if(Math.Sqrt(v1x*v1x+v1y*v1y)>=1e-12 && Math.Sqrt(v2x*v2x+v2y*v2y)>=1e-12) {
                        double ang1=Math.Atan2(v1y,v1x), ang2=Math.Atan2(v2y,v2x);
                        double delta=giro_corto(ang2-ang1);
                        double nuevo=limitar_rotacion(th[i],delta,minimo,maximo);
                        double giro_real=nuevo-th[i];
                        hubo_cambio |= Math.Abs(giro_real)>EpsCambio;
                        th[i]=nuevo;
                        // Actualizar únicamente el efector, con el giro realmente aplicado.
                        double cosGiro=Math.Cos(giro_real), sinGiro=Math.Sin(giro_real);
                        ex=ox+v1x*cosGiro-v1y*sinGiro;
                        ey=oy+v1x*sinGiro+v1y*cosGiro;
                    }
                } else {
                    double w=orientaciones[i];
                    double dx=Math.Cos(w), dy=Math.Sin(w);
                    double delta=dx*(objetivo.x-ex)+dy*(objetivo.y-ey);
                    double nuevo=Math.Max(minimo,Math.Min(a[i]+delta,maximo));
                    double desplazamiento_real=nuevo-a[i];
                    hubo_cambio |= Math.Abs(desplazamiento_real)>EpsCambio;
                    a[i]=nuevo;
                    // Trasladar únicamente el efector sobre el eje prismático.
                    ex+=dx*desplazamiento_real;
                    ey+=dy*desplazamiento_real;
                }
            }
            HuboCambio=hubo_cambio;
            // Adaptador a Unity: copiar la última configuración y sus variables.
            // No sustituimos la cinemática matricial por c.Forward().
            // Reconstruir toda la cadena una sola vez al terminar el recorrido.
            double[,] final=cin_dir(th,a);
            c.Points[0]=Vector2.zero;
            double heading=0;
            for(int i=0;i<n;i++) {
                c.Q[i]=(float)(tipoArticulacion[i]=='r'?th[i]:a[i]);
                heading+=th[i]; c.Heading[i]=(float)giro_corto(heading);
                c.Points[i+1]=new Vector2((float)final[i+1,0],(float)final[i+1,1]);
            }
        }
    }
}
