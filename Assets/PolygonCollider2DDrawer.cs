using UnityEngine;
using System.Collections.Generic;

// 直接根据PolygonCollider的边动态生成一个可视化的凸多边形
// 需要自己加MeshFilter和MeshRenderer组件，并且指定材质
public class PolygonCollider2DDrawer : MonoBehaviour
{
    void Start()
    {
        var mf = gameObject.GetComponent<MeshFilter>();
        Mesh m = new();
        PolygonCollider2D pc2d = GetComponent<PolygonCollider2D>();
        Vector3[] vts = new Vector3[pc2d.points.Length];
        for (int i = 0; i < pc2d.points.Length; ++i)
            vts[i] = pc2d.points[i];
        m.vertices = vts;
        List<int> t = new();
        for (int i = 0; i < pc2d.points.Length - 2; ++i)
        {
            int j = i + 1;
            t.Add(i);
            t.Add(j);
            t.Add(pc2d.points.Length - 1);
        }
        m.triangles = t.ToArray();
        m.RecalculateBounds();
        m.RecalculateNormals();
        mf.mesh = m;
    }
}