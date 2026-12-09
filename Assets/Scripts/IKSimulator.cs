using System;
using System.Collections.Generic;
using UnityEngine;

namespace UllIK {
    public sealed class IKSimulator : MonoBehaviour {
        [Header("Cadena: R en grados; P en unidades")]
        public List<JointConfig> joints = new List<JointConfig>();
        [Header("Generador de cadenas R")]
        [Range(2,100)] public int generatedCount=5;
        [Min(0.1f)] public float totalLength=5;
        [Header("Resolución")]
        public Vector2 target=new Vector2(2,2);
        [Min(0.000001f)] public float tolerance=0.005f;
        [Range(1,5000)] public int maxIterations=500;
        public ReachPolicy reachPolicy=ReachPolicy.Native;
        public bool continuous=true;
        public bool warmStart=false;
        [Range(1,50)] public int iterationsPerFrame=1;
        [Header("Escena")]
        public Camera sceneCamera;
        public BenchmarkRunner benchmark;
        IKRun fabrik,ccd;
        ChainVisualizer fv,cv;
        Vector3 left,right;
        Vector2 lastTarget;
        float lastTol; int lastMax; ReachPolicy lastPolicy;
        string message="";
        bool dragging, dragLeft;
        void Start() {
            if(sceneCamera==null) sceneCamera=Camera.main;
            if(sceneCamera==null) { sceneCamera=new GameObject("IK Camera").AddComponent<Camera>(); sceneCamera.tag="MainCamera"; }
            if(benchmark==null) benchmark=GetComponent<BenchmarkRunner>();
            if(benchmark==null) benchmark=gameObject.AddComponent<BenchmarkRunner>();
            if(joints.Count==0) Generate(); else ApplyConfiguration();
        }
        [ContextMenu("Generate uniform R chain")]
        public void Generate() {
            int n=Mathf.Clamp(generatedCount,2,100); joints.Clear();
            for(int i=0;i<n;i++) joints.Add(JointConfig.R(Mathf.Max(0.1f,totalLength)/n,i==0?25f:(i%2==0?45f:-60f)));
            if(Application.isPlaying) ApplyConfiguration();
        }
        [ContextMenu("Load practice P-R-P-R-R")]
        public void Practice() {
            joints=new List<JointConfig>{JointConfig.P(1,0,3),JointConfig.R(2,90),JointConfig.P(3,2,6),JointConfig.R(1,10,true,-45,45),JointConfig.R(1,10)};
            target=new Vector2(5,5); if(Application.isPlaying) ApplyConfiguration();
        }
        [ContextMenu("Load R-R aligned case")]
        public void Aligned() {
            joints=new List<JointConfig>{JointConfig.R(1,0),JointConfig.R(1,0)}; target=new Vector2(1.2f,0); if(Application.isPlaying) ApplyConfiguration();
        }
        [ContextMenu("Apply configuration / rebuild")]
        public void ApplyConfiguration() {
            if(!Application.isPlaying) return;
            try {
                var f=new KinematicChain(joints); var c=new KinematicChain(joints);
                if(fv!=null) fv.Dispose(); if(cv!=null) cv.Dispose();
                float offset=f.Reach+0.65f; left=new Vector3(-offset,0,0); right=new Vector3(offset,0,0);
                fv=new ChainVisualizer(transform,"FABRIK chain",f,left,new Color(0.18f,0.83f,0.57f));
                cv=new ChainVisualizer(transform,"CCD chain",c,right,new Color(0.28f,0.62f,1f));
                Begin(f,c); FrameCamera(); Draw(); message="Configuración aplicada.";
            } catch(Exception e) { message=e.Message; Debug.LogWarning(e.Message); }
        }
        void Begin(KinematicChain f,KinematicChain c) {
            fabrik=new IKRun(f,new FABRIKSolver(),target,tolerance,maxIterations,reachPolicy);
            ccd=new IKRun(c,new CCDSolver(),target,tolerance,maxIterations,reachPolicy);
            lastTarget=target; lastTol=tolerance; lastMax=maxIterations; lastPolicy=reachPolicy;
        }
        void Restart(bool retain) { if(fabrik==null) return; var f=fabrik.Chain; var c=ccd.Chain; if(!retain){f.Reset();c.Reset();} Begin(f,c); Draw(); }
        void FrameCamera() {
            if(fabrik==null||sceneCamera==null) return;
            float reach=fabrik.Chain.Reach; float span=Mathf.Max(reach,target.magnitude)*1.12f;
            sceneCamera.orthographic=true; sceneCamera.transform.position=new Vector3(0,0,-30); sceneCamera.transform.rotation=Quaternion.identity;
            sceneCamera.orthographicSize=Mathf.Max(span*1.25f,(right.x+span)/Mathf.Max(0.2f,sceneCamera.aspect));
            sceneCamera.clearFlags=CameraClearFlags.SolidColor; sceneCamera.backgroundColor=new Color(0.075f,0.105f,0.15f);
        }
        void Draw() { if(fabrik==null) return; fv.Draw(fabrik.Chain,target); cv.Draw(ccd.Chain,target); }
        void Update() {
            if(fabrik==null) return;
            if(target!=lastTarget || tolerance!=lastTol || maxIterations!=lastMax || reachPolicy!=lastPolicy) Restart(warmStart);
            if(continuous && (benchmark==null||!benchmark.Running)) { for(int i=0;i<Mathf.Max(1,iterationsPerFrame);i++) { fabrik.Advance();ccd.Advance(); } Draw(); }
        }
        const float MenuTop = 8f;
        const float MenuHeight = 180f;
        void OnGUI() {
            if(fabrik==null) { GUI.Label(new Rect(10,10,Screen.width-20,30),message); return; }
            GUILayout.BeginArea(new Rect(10,MenuTop,Mathf.Max(100,Screen.width-20),MenuHeight),GUI.skin.box);
            GUILayout.Label("FABRIK vs CCD | Manipuladores planos R/P | arrastra el objetivo en cualquiera de las mitades");
            GUILayout.BeginHorizontal();
            if(GUILayout.Button("Regenerar / aplicar Inspector")) ApplyConfiguration();
            if(GUILayout.Button("Reset")) { continuous=false;Restart(false); }
            if(GUILayout.Button("Iterar")) { continuous=false;fabrik.Advance();ccd.Advance();Draw(); }
            if(GUILayout.Button("Resolver")) { continuous=false;Restart(false);fabrik.Finish();ccd.Finish();Draw(); }
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal(); continuous=GUILayout.Toggle(continuous,"Continuo"); warmStart=GUILayout.Toggle(warmStart,"Reutilizar postura");
            if(GUILayout.Button("R uniforme")) Generate(); if(GUILayout.Button("Práctica P-R-P-R-R")) Practice(); if(GUILayout.Button("R-R alineado")) Aligned();
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal(); GUILayout.Label(Format(fabrik)); GUILayout.Label(Format(ccd)); GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal(); if(benchmark!=null && !benchmark.Running && GUILayout.Button("Ejecutar benchmark + validación")) benchmark.Run();
            if(benchmark!=null) GUILayout.Label(benchmark.Message); GUILayout.EndHorizontal();
            GUILayout.Label(message); GUILayout.EndArea();
            Event e=Event.current;
            if(e.type==EventType.MouseDown && e.button==0 && e.mousePosition.y>MenuTop+MenuHeight+2f) { dragging=true; dragLeft=e.mousePosition.x<Screen.width/2f; MoveTarget(e.mousePosition);e.Use(); }
            else if(e.type==EventType.MouseDrag && dragging) { MoveTarget(e.mousePosition);e.Use(); }
            else if(e.type==EventType.MouseUp && dragging) { dragging=false;e.Use(); }
            float y=Screen.height-30;
            GUI.Label(new Rect(10,y,Screen.width/2f,24),"FABRIK (verde) | P: amarillo");
            GUI.Label(new Rect(Screen.width/2f+10,y,Screen.width/2f-20,24),"CCD (azul) | P: amarillo");
        }
        static string Format(IKRun run) { return string.Format("{0}: e={1:F5} | iter={2} | {3} | {4:F3} ms",run.Solver.Name,run.Error,run.Iterations,run.Status,run.Milliseconds); }
        void MoveTarget(Vector2 mouse) {
            Vector3 p=sceneCamera.ScreenToWorldPoint(new Vector3(mouse.x,Screen.height-mouse.y,30)); p=transform.InverseTransformPoint(p)-(dragLeft?left:right);
            float r=fabrik.Chain.Reach*1.35f; target=Vector2.ClampMagnitude(new Vector2(p.x,p.y),r); Restart(warmStart);
        }
        void OnDestroy() { if(fv!=null) fv.Dispose(); if(cv!=null) cv.Dispose(); }
    }
}
