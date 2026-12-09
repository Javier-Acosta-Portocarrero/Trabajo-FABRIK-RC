using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;
using Random = System.Random;

namespace UllIK {
    public sealed class BenchmarkRunner : MonoBehaviour {
        [Header("Benchmark reproducible")]
        public int seed=2027;
        [Range(10,300)] public int casesPerGroup=100;
        [Range(1,5000)] public int maxIterations=500;
        [Min(0.000001f)] public float normalizedTolerance=0.001f;
        public bool includeConstraints=true;
        public bool Running {get; private set;}
        public string Message {get; private set;}="Benchmark listo";
        public string OutputPath {get; private set;}
        static readonly CultureInfo Inv=CultureInfo.InvariantCulture;
        sealed class TestCase {
            public int id; public string experiment,group; public JointConfig[] joints; public Vector2 target; public ReachPolicy policy; public bool? reachable; public bool trace;
        }
        [ContextMenu("Run benchmark")]
        public void Run() { if(Application.isPlaying&&!Running) StartCoroutine(Execute()); }
        static string F(double x) { return x.ToString("G17",Inv); }
        static string F(float x) { return x.ToString("G9",Inv); }
        static string B(bool b) { return b?"1":"0"; }
        static float U(Random r,float a,float b) { return a+(b-a)*(float)r.NextDouble(); }
        static Vector2 Polar(float r,float angle) { return KinematicChain.Direction(angle)*r; }
        static JointConfig[] Uniform(int n,float total,Random r,float limit=180) {
            var a=new JointConfig[n]; for(int i=0;i<n;i++) a[i]=JointConfig.R(total/n,U(r,-limit,limit),limit<180,-limit,limit); return a;
        }
        static JointConfig[] Copy(JointConfig[] a) { return Array.ConvertAll(a,j=>j.Copy()); }
        void Add(List<TestCase> l,string exp,string group,JointConfig[] j,Vector2 t,ReachPolicy p,bool? reachable,bool trace=false) {
            l.Add(new TestCase{id=l.Count,experiment=exp,group=group,joints=Copy(j),target=t,policy=p,reachable=reachable,trace=trace});
        }
        List<TestCase> BuildCases() {
            var rng=new Random(seed); var l=new List<TestCase>();
            // Reutilizar casos entre escalabilidad y convergencia.
            float[] bounds={0.1f,0.4f,0.8f,0.95f}; string[] groups={"interior","middle","outer"};
            foreach(int n in new[]{3,5,10,20,50}) for(int g=0;g<3;g++) for(int k=0;k<casesPerGroup;k++) {
                var j=Uniform(n,5,rng); var t=Polar(5*U(rng,bounds[g],bounds[g+1]),U(rng,-Mathf.PI,Mathf.PI));
                Add(l,"scale",groups[g],j,t,ReachPolicy.IterativeOnly,true,n==5 && k<3);
            }
            // Mismos ángulos iniciales y dirección al cambiar el radio o la política.
            for(int k=0;k<Mathf.Min(casesPerGroup,30);k++) {
                var j=Uniform(5,5,rng); float dir=U(rng,-Mathf.PI,Mathf.PI);
                foreach(float rho in new[]{0.5f,0.9f,0.99f,1f,1.05f,1.2f}) {
                    var t=Polar(5*rho,dir); string group=rho.ToString("0.00",Inv);
                    Add(l,"reach",group,j,t,ReachPolicy.Native,rho<=1,k==0);
                    if(rho>1) Add(l,"reach",group,j,t,ReachPolicy.SharedRadial,false,k==0);
                }
            }
            // Corona interior: longitudes 3 y 1, radio mínimo 2.
            for(int k=0;k<Mathf.Min(casesPerGroup,20);k++) {
                var j=new[]{JointConfig.R(3,U(rng,-180,180)),JointConfig.R(1,U(rng,-180,180))};
                var t=Polar(1,U(rng,-Mathf.PI,Mathf.PI)); Add(l,"inner","r=1",j,t,ReachPolicy.Native,false,k==0); Add(l,"inner","r=1",j,t,ReachPolicy.SharedRadial,false,k==0);
            }
            // Objetivos y perturbaciones deterministas: la cadena no puede salir de una alineación por simple proyección.
            foreach(float r in new[]{1f,1.2f,1.5f}) foreach(float a in new[]{0f,0.1f,1f,2f,15f}) {
                var j=new[]{JointConfig.R(1,a),JointConfig.R(1,-a)};
                Add(l,"initial",a.ToString("0.0",Inv),j,new Vector2(r,0),ReachPolicy.IterativeOnly,true,true);
            }
            if(includeConstraints) {
                // Objetivos generados por cinemática directa: son alcanzables incluso bajo límites.
                // Parejas de muestras usan las mismas fracciones aleatorias de los intervalos.
                for(int k=0;k<casesPerGroup;k++) {
                    float[] ini=new float[5], dest=new float[5]; for(int i=0;i<5;i++){ini[i]=U(rng,-1,1);dest[i]=U(rng,-1,1);}
                    foreach(float lim in new[]{180f,90f,45f,15f}) {
                        var j=new JointConfig[5]; var truth=new JointConfig[5];
                        for(int i=0;i<5;i++){j[i]=JointConfig.R(1,ini[i]*lim,lim<180,-lim,lim);truth[i]=JointConfig.R(1,dest[i]*lim,lim<180,-lim,lim);}
                        var c=new KinematicChain(truth); Add(l,"limits",lim.ToString("0",Inv),j,c.Points[c.Count],ReachPolicy.IterativeOnly,true,k==0);
                    }
                }
                var practice=new[]{JointConfig.P(1,0,3),JointConfig.R(2,90),JointConfig.P(3,2,6),JointConfig.R(1,10,true,-45,45),JointConfig.R(1,10)};
                Add(l,"mixed","practice_5_5",practice,new Vector2(5,5),ReachPolicy.IterativeOnly,null,true);
                Add(l,"mixed","practice_10_0",practice,new Vector2(10,0),ReachPolicy.IterativeOnly,null,true);
                for(int k=0;k<casesPerGroup;k++) {
                    var truth=Copy(practice);
                    foreach(var j in truth) j.initial=j.type==JointType.Prismatic||j.limited?U(rng,j.min,j.max):U(rng,-180,180);
                    var c=new KinematicChain(truth); Add(l,"mixed","known_reachable",practice,c.Points[c.Count],ReachPolicy.IterativeOnly,true,k<3);
                }
            }
            return l;
        }
        IEnumerator Execute() {
            Running=true; Message="Validando y preparando casos…"; yield return null;
            List<TestCase> cases=null; StreamWriter results=null, curves=null, specs=null; int failures=0; bool ready=false;
            try {
                OutputPath=Path.Combine(Application.persistentDataPath,"FABRIK_"+DateTime.Now.ToString("yyyyMMdd_HHmmss_fff",Inv)); Directory.CreateDirectory(OutputPath);
                string validation=IKValidation.Run(); File.WriteAllText(Path.Combine(OutputPath,"validation.txt"),validation);
                if(validation.Contains("FAIL")) throw new InvalidOperationException("Validación fallida; ver validation.txt");
                cases=BuildCases();
                results=new StreamWriter(Path.Combine(OutputPath,"results.csv"),false,new UTF8Encoding(false)); curves=new StreamWriter(Path.Combine(OutputPath,"convergence.csv"),false,new UTF8Encoding(false)); specs=new StreamWriter(Path.Combine(OutputPath,"cases.csv"),false,new UTF8Encoding(false));
                results.WriteLine("case_id,experiment,group,policy,algorithm,joints,reach,target_x,target_y,reachable,tolerance,max_iterations,iterations,shortcuts,error,error_normalized,best_residual,geometry_violation,time_ms,success,status");
                curves.WriteLine("case_id,experiment,group,policy,algorithm,iteration,shortcuts,error,error_normalized");
                specs.WriteLine("case_id,joint_index,type,length,initial,limited,min,max");
                File.WriteAllText(Path.Combine(OutputPath,"environment.txt"),$"Unity={Application.unityVersion}\nPlatform={Application.platform}\nOS={SystemInfo.operatingSystem}\nCPU={SystemInfo.processorType}\nEditor={Application.isEditor}\nSeed={seed}\nCasesPerGroup={casesPerGroup}\nToleranceNormalized={F(normalizedTolerance)}\nMaxIterations={maxIterations}\nIncludeConstraints={includeConstraints}\nCCD=Optimized Python practice port; homogeneous 4x4 FK at start and end of sweep; no-change stopping (1e-12)\nFABRIK=Original R-only passes; grouped collinear R/P variable-length segments for mixed chains\nTime=Sum of Stopwatch timestamps around each Advance; allocations of first FABRIK buffer included; trace and rendering excluded.\n");
                for(int i=0;i<20;i++) { var j=cases[i%cases.Count]; foreach(IIKSolver s in new IIKSolver[]{new FABRIKSolver(),new CCDSolver()}) { var c=new KinematicChain(j.joints); new IKRun(c,s,j.target,normalizedTolerance*c.Reach,maxIterations,j.policy).Finish(); } }
                ready=true;
            } catch(Exception e) { Message=e.Message; Debug.LogException(e); }
            if(!ready||results==null||curves==null||specs==null||cases==null) { results?.Dispose();curves?.Dispose();specs?.Dispose();Running=false;yield break; }
            try {
                for(int k=0;k<cases.Count;k++) {
                    bool ok=true;
                    try { var c=cases[k]; for(int j=0;j<c.joints.Length;j++){var s=c.joints[j]; specs.WriteLine(string.Join(",",c.id,j,s.type,F(s.length),F(s.initial),B(s.limited),F(s.min),F(s.max)));}
                        // Alternar orden de ejecución para reducir el sesgo temporal.
                        if(k%2==0){Measure(c,new FABRIKSolver(),results,curves);Measure(c,new CCDSolver(),results,curves);}else{Measure(c,new CCDSolver(),results,curves);Measure(c,new FABRIKSolver(),results,curves);}
                    } catch(Exception e) { failures++; ok=false; Debug.LogException(e); }
                    if(!ok||k%16==0) { Message=$"Casos: {k+1}/{cases.Count}"; yield return null; }
                }
                Message=$"Finalizado: {cases.Count} casos, {failures} excepciones. {OutputPath}"; Debug.Log(Message);
            } finally { results.Dispose();curves.Dispose();specs.Dispose();Running=false; }
        }
        void Measure(TestCase tc,IIKSolver s,StreamWriter results,StreamWriter curves) {
            var c=new KinematicChain(tc.joints); var run=new IKRun(c,s,tc.target,normalizedTolerance*c.Reach,maxIterations,tc.policy);
            // La traza se escribe fuera del intervalo medido.
            if(tc.trace) Trace(tc,run,curves);
            run.Finish(tc.trace ? (Action<IKRun>)(r=>Trace(tc,r,curves)) : null);
            results.WriteLine(string.Join(",",tc.id,tc.experiment,tc.group,tc.policy,s.Name,c.Count,F(c.Reach),F(tc.target.x),F(tc.target.y),tc.reachable.HasValue?B(tc.reachable.Value):"",F(run.Tolerance),run.MaxIterations,run.Iterations,run.Shortcuts,F(run.Error),F(run.Error/c.Reach),F(c.BestResidual(tc.target)),F(c.GeometryViolation()),F(run.Milliseconds),B(run.Success),run.Status));
        }
        static void Trace(TestCase tc,IKRun r,StreamWriter w) { w.WriteLine(string.Join(",",tc.id,tc.experiment,tc.group,tc.policy,r.Solver.Name,r.Iterations,r.Shortcuts,F(r.Error),F(r.Error/r.Chain.Reach))); }
    }
}
