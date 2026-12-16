using System;
using System.Collections.Generic;
using System.Globalization;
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
        bool configOpen;
        Vector2 configScroll;
        readonly List<JointDraft> jointDrafts = new List<JointDraft>();
        string draftCount, draftLength, draftX, draftY, draftTolerance, draftMax, draftPerFrame;
        string configError = "";
        bool draftContinuous, draftWarmStart;
        ReachPolicy draftPolicy;

        // Campos de texto independientes para poder editar signos y decimales
        // sin alterar la cadena hasta pulsar Aplicar.
        sealed class JointDraft {
            public JointType type;
            public string length, initial, min, max;
            public bool limited;

            public JointDraft(JointConfig j) {
                type=j.type;
                length=Number(j.length); initial=Number(j.initial);
                min=Number(j.min); max=Number(j.max); limited=j.limited;
            }

            public void ChangeType(JointType newType) {
                if(type==newType) return;
                type=newType;
                if(type==JointType.Revolute) {
                    length="1"; initial="0"; min="-180"; max="180"; limited=false;
                } else {
                    initial="1"; min="0"; max="2"; limited=true;
                }
            }

            public JointConfig Read(int i) {
                string name="Articulación "+(i+1)+": ";
                float start=ReadFloat(initial,name+"valor inicial");
                if(type==JointType.Revolute) {
                    float l=ReadFloat(length,name+"longitud");
                    if(l<=0) throw new ArgumentException(name+"la longitud debe ser positiva.");
                    float lo=limited?ReadFloat(min,name+"ángulo mínimo"):-180f;
                    float hi=limited?ReadFloat(max,name+"ángulo máximo"):180f;
                    if(lo < -180f || hi > 180f || lo>hi)
                        throw new ArgumentException(name+"límites angulares entre -180 y 180, con mínimo <= máximo.");
                    return JointConfig.R(l,start,limited,lo,hi);
                }
                float pmin=ReadFloat(min,name+"extensión mínima");
                float pmax=ReadFloat(max,name+"extensión máxima");
                if(pmin<0 || pmin>pmax)
                    throw new ArgumentException(name+"se requiere 0 <= mínimo <= máximo.");
                return JointConfig.P(start,pmin,pmax);
            }
        }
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
            if(fabrik==null || configOpen) return;
            if(target!=lastTarget || tolerance!=lastTol || maxIterations!=lastMax || reachPolicy!=lastPolicy) Restart(warmStart);
            if(continuous && (benchmark==null||!benchmark.Running)) { for(int i=0;i<Mathf.Max(1,iterationsPerFrame);i++) { fabrik.Advance();ccd.Advance(); } Draw(); }
        }
        const float MenuTop = 8f;
        const float MenuHeight = 180f;
        void OnGUI() {
            if(configOpen) { DrawConfigurationMenu(); return; }
            if(fabrik==null) {
                GUI.Label(new Rect(10,10,Screen.width-20,30),message);
                if(GUI.Button(new Rect(10,48,180,30),"Configurar")) OpenConfigurationMenu();
                return;
            }
            GUILayout.BeginArea(new Rect(10,MenuTop,Mathf.Max(100,Screen.width-20),MenuHeight),GUI.skin.box);
            GUILayout.Label("FABRIK vs CCD | Manipuladores planos R/P | arrastra el objetivo en cualquiera de las mitades");
            GUILayout.BeginHorizontal();
            bool canConfigure=benchmark==null || !benchmark.Running;
            GUI.enabled=canConfigure;
            if(GUILayout.Button("Configurar")) OpenConfigurationMenu();
#if UNITY_EDITOR
            if(GUILayout.Button("Aplicar Inspector")) ApplyConfiguration();
#endif
            GUI.enabled=true;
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
            if(configOpen) return;
            Event e=Event.current;
            if(e.type==EventType.MouseDown && e.button==0 && e.mousePosition.y>MenuTop+MenuHeight+2f) { dragging=true; dragLeft=e.mousePosition.x<Screen.width/2f; MoveTarget(e.mousePosition);e.Use(); }
            else if(e.type==EventType.MouseDrag && dragging) { MoveTarget(e.mousePosition);e.Use(); }
            else if(e.type==EventType.MouseUp && dragging) { dragging=false;e.Use(); }
            float y=Screen.height-30;
            GUI.Label(new Rect(10,y,Screen.width/2f,24),"FABRIK (verde) | P: amarillo");
            GUI.Label(new Rect(Screen.width/2f+10,y,Screen.width/2f-20,24),"CCD (azul) | P: amarillo");
        }
        static string Number(float value) {
            return value.ToString("G9",CultureInfo.InvariantCulture);
        }

        static float ReadFloat(string value,string label) {
            float result;
            if(!float.TryParse(value.Trim().Replace(',','.'),NumberStyles.Float,
                    CultureInfo.InvariantCulture,out result) || !KinematicChain.Finite(result))
                throw new ArgumentException(label+": introduce un número válido.");
            return result;
        }

        static int ReadInt(string value,string label,int min,int max) {
            int result;
            if(!int.TryParse(value.Trim(),NumberStyles.Integer,CultureInfo.InvariantCulture,out result)
                    || result<min || result>max)
                throw new ArgumentException(label+": introduce un entero entre "+min+" y "+max+".");
            return result;
        }

        void OpenConfigurationMenu() {
            jointDrafts.Clear();
            foreach(JointConfig j in joints) jointDrafts.Add(new JointDraft(j));
            draftCount=jointDrafts.Count.ToString(CultureInfo.InvariantCulture);
            draftLength=Number(totalLength);
            draftX=Number(target.x); draftY=Number(target.y);
            draftTolerance=Number(tolerance);
            draftMax=maxIterations.ToString(CultureInfo.InvariantCulture);
            draftPerFrame=iterationsPerFrame.ToString(CultureInfo.InvariantCulture);
            draftContinuous=continuous; draftWarmStart=warmStart; draftPolicy=reachPolicy;
            configError=""; configScroll=Vector2.zero; dragging=false; configOpen=true;
        }

        static string Field(string label,string value) {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label,GUILayout.ExpandWidth(true));
            string result=GUILayout.TextField(value,GUILayout.Width(90));
            GUILayout.EndHorizontal();
            return result;
        }

        void AdjustDraftCount(bool uniform) {
            try {
                int n=ReadInt(draftCount,"Número de articulaciones",uniform?2:1,100);
                if(uniform) {
                    float l=ReadFloat(draftLength,"Longitud total");
                    if(l<0.1f) throw new ArgumentException("Longitud total: mínimo 0.1.");
                    jointDrafts.Clear();
                    for(int i=0;i<n;i++)
                        jointDrafts.Add(new JointDraft(JointConfig.R(l/n,i==0?25f:(i%2==0?45f:-60f))));
                } else {
                    while(jointDrafts.Count>n) jointDrafts.RemoveAt(jointDrafts.Count-1);
                    while(jointDrafts.Count<n) jointDrafts.Add(new JointDraft(JointConfig.R(1,0)));
                }
                configError="";
            } catch(ArgumentException e) { configError=e.Message; }
        }

        void AddDraft(JointType type) {
            if(jointDrafts.Count>=100) return;
            jointDrafts.Add(new JointDraft(type==JointType.Revolute?JointConfig.R(1,0):JointConfig.P(1,0,2)));
            draftCount=jointDrafts.Count.ToString(CultureInfo.InvariantCulture);
            configError="";
        }

        void DrawConfigurationMenu() {
            // Fondo opaco para aislar visualmente la configuración de la escena.
            Color previousColor=GUI.color;
            GUI.color=new Color(0.075f,0.105f,0.15f,1f);
            GUI.DrawTexture(new Rect(0,0,Screen.width,Screen.height),Texture2D.whiteTexture);
            GUI.color=previousColor;

            float width=Mathf.Min(900f,Screen.width-20f);
            float height=Screen.height-20f;
            GUILayout.BeginArea(new Rect((Screen.width-width)*0.5f,10,width,height),GUI.skin.box);
            GUILayout.Label("CONFIGURACIÓN DEL SIMULADOR");
            configScroll=GUILayout.BeginScrollView(configScroll);
            GUILayout.Space(8);
            GUILayout.Label("Objetivo y resolución");
            draftX=Field("Objetivo X",draftX); draftY=Field("Objetivo Y",draftY);
            draftTolerance=Field("Tolerancia",draftTolerance);
            draftMax=Field("Máximo de iteraciones",draftMax);
            draftPerFrame=Field("Iteraciones por fotograma",draftPerFrame);
            GUILayout.Label("Política de alcance");
            draftPolicy=(ReachPolicy)GUILayout.SelectionGrid((int)draftPolicy,
                new[]{"Nativa","Radial compartida","Solo iterativa"},1);
            draftContinuous=GUILayout.Toggle(draftContinuous,"Continuo");
            draftWarmStart=GUILayout.Toggle(draftWarmStart,"Reutilizar postura");
            GUILayout.Space(8);
            GUILayout.Label("Cadena cinemática");
            draftCount=Field("Articulaciones",draftCount);
            draftLength=Field("Longitud total (generador R)",draftLength);
            GUILayout.BeginHorizontal();
            if(GUILayout.Button("Ajustar cantidad")) AdjustDraftCount(false);
            if(GUILayout.Button("Generar R uniformes")) AdjustDraftCount(true);
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            GUI.enabled=jointDrafts.Count<100;
            if(GUILayout.Button("+ Revolución (R)")) AddDraft(JointType.Revolute);
            if(GUILayout.Button("+ Prismática (P)")) AddDraft(JointType.Prismatic);
            GUI.enabled=true;
            GUILayout.EndHorizontal();
            GUILayout.Label("R: longitud fija y ángulo en grados. P: extensión en unidades.");

            int remove=-1;
            for(int i=0;i<jointDrafts.Count;i++) {
                JointDraft j=jointDrafts[i];
                GUILayout.BeginVertical(GUI.skin.box);
                GUILayout.BeginHorizontal();
                GUILayout.Label("Articulación "+(i+1));
                j.ChangeType((JointType)GUILayout.Toolbar((int)j.type,new[]{"R","P"},GUILayout.Width(90)));
                GUI.enabled=jointDrafts.Count>1;
                if(GUILayout.Button("Eliminar",GUILayout.Width(75))) remove=i;
                GUI.enabled=true;
                GUILayout.EndHorizontal();
                if(j.type==JointType.Revolute) {
                    j.length=Field("Longitud",j.length);
                    j.initial=Field("Ángulo inicial (°)",j.initial);
                    j.limited=GUILayout.Toggle(j.limited,"Limitar ángulo");
                    if(j.limited) {
                        j.min=Field("Ángulo mínimo (°)",j.min);
                        j.max=Field("Ángulo máximo (°)",j.max);
                    }
                } else {
                    j.initial=Field("Extensión inicial",j.initial);
                    j.min=Field("Extensión mínima",j.min);
                    j.max=Field("Extensión máxima",j.max);
                }
                GUILayout.EndVertical();
            }
            if(remove>=0) {
                jointDrafts.RemoveAt(remove);
                draftCount=jointDrafts.Count.ToString(CultureInfo.InvariantCulture);
            }

            GUILayout.EndScrollView();
            if(!string.IsNullOrEmpty(configError)) GUILayout.Label(configError);
            GUILayout.BeginHorizontal();
            if(GUILayout.Button("Cancelar",GUILayout.Height(32))) configOpen=false;
            if(GUILayout.Button("Aplicar y volver",GUILayout.Height(32))) ApplyDraft();
            GUILayout.EndHorizontal();
            GUILayout.EndArea();
        }

        void ApplyDraft() {
            try {
                int n=ReadInt(draftCount,"Número de articulaciones",1,100);
                if(n!=jointDrafts.Count)
                    throw new ArgumentException("Pulsa Ajustar cantidad o Generar R uniformes antes de aplicar.");
                float length=ReadFloat(draftLength,"Longitud total del generador");
                if(length<0.1f) throw new ArgumentException("Longitud total del generador: mínimo 0.1.");
                float x=ReadFloat(draftX,"Objetivo X"), y=ReadFloat(draftY,"Objetivo Y");
                float tol=ReadFloat(draftTolerance,"Tolerancia");
                if(tol<0.000001f) throw new ArgumentException("Tolerancia: mínimo 0.000001.");
                int max=ReadInt(draftMax,"Máximo de iteraciones",1,5000);
                int perFrame=ReadInt(draftPerFrame,"Iteraciones por fotograma",1,50);
                var newJoints=new List<JointConfig>(n);
                for(int i=0;i<n;i++) newJoints.Add(jointDrafts[i].Read(i));
                // Validar el modelo antes de cambiar la configuración activa.
                new KinematicChain(newJoints);

                joints=newJoints;
                generatedCount=Mathf.Clamp(n,2,100); totalLength=length;
                target=new Vector2(x,y); tolerance=tol; maxIterations=max;
                iterationsPerFrame=perFrame; reachPolicy=draftPolicy;
                continuous=draftContinuous; warmStart=draftWarmStart;
                configOpen=false;
                ApplyConfiguration();
            } catch(ArgumentException e) { configError=e.Message; }
        }

        static string Format(IKRun run) { return string.Format("{0}: e={1:F5} | iter={2} | {3} | {4:F3} ms",run.Solver.Name,run.Error,run.Iterations,run.Status,run.Milliseconds); }
        void MoveTarget(Vector2 mouse) {
            Vector3 p=sceneCamera.ScreenToWorldPoint(new Vector3(mouse.x,Screen.height-mouse.y,30)); p=transform.InverseTransformPoint(p)-(dragLeft?left:right);
            float r=fabrik.Chain.Reach*1.35f; target=Vector2.ClampMagnitude(new Vector2(p.x,p.y),r); Restart(warmStart);
        }
        void OnDestroy() { if(fv!=null) fv.Dispose(); if(cv!=null) cv.Dispose(); }
    }
}
