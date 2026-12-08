#if UNITY_EDITOR
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using System.IO;
using UllIK;

public static class IKSceneBuilder {
    [MenuItem("Robótica/Crear laboratorio FABRIK")]
    public static void Build() {
        if(!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        Scene scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        var cam=new GameObject("Main Camera").AddComponent<Camera>(); cam.tag="MainCamera"; cam.transform.position=new Vector3(0,0,-30); cam.orthographic=true; cam.orthographicSize=8;
        var go=new GameObject("IK Laboratory"); var sim=go.AddComponent<IKSimulator>(); sim.sceneCamera=cam; sim.benchmark=go.AddComponent<BenchmarkRunner>(); sim.Generate();
        Directory.CreateDirectory("Assets/Scenes"); string path=AssetDatabase.GenerateUniqueAssetPath("Assets/Scenes/IKLaboratory.unity");
        EditorSceneManager.SaveScene(scene,path); AssetDatabase.Refresh(); Selection.activeGameObject=go;
    }
}
#endif
