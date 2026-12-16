using UnityEngine;

namespace UllIK {
  public sealed class ChainVisualizer {
    private readonly Transform root;
    private readonly GameObject[] joints, links;
    private readonly GameObject goal;
    private readonly Material main, prism, target;
    private readonly float thickness;

    public ChainVisualizer(Transform parent, string name, KinematicChain c,
                           Vector3 offset, Color color) {
      root = new GameObject(name).transform;
      root.SetParent(parent, false);
      root.localPosition = offset;
      thickness = Mathf.Clamp(c.Reach * 0.018f, 0.025f, 0.18f);
      main = MakeMaterial(color);
      prism = MakeMaterial(new Color(0.95f, 0.68f, 0.22f));
      target = MakeMaterial(new Color(1f, 0.20f, 0.25f));
      joints = new GameObject[c.Count + 1];
      links = new GameObject[c.Count];

      // Representamos las articulaciones mediante esferas.
      for (int i = 0; i < joints.Length; i++) {
        joints[i] = Primitive(PrimitiveType.Sphere, "P" + i, main);
        joints[i].transform.localScale = Vector3.one * thickness * 2.1f;
      }
      // Los segmentos prismáticos se representan en amarillo.
      for (int i = 0; i < links.Length; i++) {
        links[i] = Primitive(PrimitiveType.Cylinder, "Link" + i,
                             c.Joints[i].type == JointType.Prismatic ? prism : main);
      }
      goal = Primitive(PrimitiveType.Sphere, "Target", target);
      goal.transform.localScale = Vector3.one * thickness * 2.7f;
    }

    private static Material MakeMaterial(Color color) {
      Shader shader = UnityEngine.Rendering.GraphicsSettings
          .currentRenderPipeline != null
          ? Shader.Find("Universal Render Pipeline/Unlit")
          : Shader.Find("Unlit/Color");
      if (shader == null) {
        shader = Shader.Find("Unlit/Color");
      }
      if (shader == null) {
        shader = Shader.Find("Standard");
      }
      var m = new Material(shader);
      if (m.HasProperty("_BaseColor")) {
        m.SetColor("_BaseColor", color);
      }
      if (m.HasProperty("_Color")) {
        m.SetColor("_Color", color);
      }
      return m;
    }

    private GameObject Primitive(PrimitiveType kind, string name, Material m) {
      var obj = GameObject.CreatePrimitive(kind);
      obj.name = name;
      obj.transform.SetParent(root, false);
      obj.GetComponent<Renderer>().sharedMaterial = m;
      var collider = obj.GetComponent<Collider>();
      if (collider != null) {
        collider.enabled = false;
        Object.Destroy(collider);
      }
      return obj;
    }

    private static Vector3 XY(Vector2 p) {
      return new Vector3(p.x, p.y, 0);
    }

    public void Draw(KinematicChain c, Vector2 t) {
      for (int i = 0; i < joints.Length; i++) {
        joints[i].transform.localPosition = XY(c.Points[i]);
      }
      // Ajustamos los segmentos a las posiciones de sus extremos.
      for (int i = 0; i < links.Length; i++) {
        Vector3 a = XY(c.Points[i]);
        Vector3 b = XY(c.Points[i + 1]);
        Vector3 d = b - a;
        var obj = links[i];
        obj.SetActive(d.sqrMagnitude > 1e-12f);
        obj.transform.localPosition = (a + b) * 0.5f;
        if (d.sqrMagnitude > 1e-12f) {
          obj.transform.localRotation = Quaternion.FromToRotation(
              Vector3.up, d.normalized);
        }
        obj.transform.localScale = new Vector3(thickness, d.magnitude * 0.5f,
                                                thickness);
      }
      goal.transform.localPosition = XY(t) + new Vector3(0, 0, -thickness * 1.6f);
    }

    public void Dispose() {
      Object.Destroy(root.gameObject);
      Object.Destroy(main);
      Object.Destroy(prism);
      Object.Destroy(target);
    }
  }
}