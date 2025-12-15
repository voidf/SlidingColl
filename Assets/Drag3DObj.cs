using UnityEngine;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine.EventSystems;
using UnityEngine.InputSystem;

// 需要自己上RigidBody2D、Collider2D
// 3D的应该也行？

public class Drag3DObj : MonoBehaviour
{
    Vector2 mousedownpos = Vector2.positiveInfinity;
    Vector3 mouseworldpos;
    Vector3 objscreenpoint;
    Vector3 objPrevWorldPos;

    public GameObject obstacleRoot;

    public List<List<Vector2>> dilationCache;
    PolygonCollider2D p2d;
    void Start()
    {
        dilationCache = new();
        p2d = GetComponent<PolygonCollider2D>();
        var selfpoints = p2d.points.Select(p => -p).ToList();

        foreach (Transform obstacle in obstacleRoot.transform)
        {
            var po = obstacle.GetComponent<PolygonCollider2D>().points.ToList();
            var d = Geometry.Dilation2D(selfpoints, po);
            for (int i = 0; i < d.Count; ++i)
            {
                d[i] += (Vector2)obstacle.position;
            }
            for (int i = 0; i < d.Count; ++i)
            {
                var j = (i + 1) % d.Count;
                Debug.DrawLine(d[i], d[j], Color.yellow, 99990f);
            }
            dilationCache.Add(d);
        }

        mousedownpos = Vector2.positiveInfinity;
    }
    void OnMouseEnter()
    {
        // Debug.Log($"Mouse Enter {Mouse.current.position.value}");
    }

    void OnMouseDown()
    {
        // Debug.Log($"Mouse Down {Mouse.current.position.value}");
        mousedownpos = Mouse.current.position.value;
        objscreenpoint = Camera.main.WorldToScreenPoint(transform.position);
        mouseworldpos = Camera.main.ScreenToWorldPoint(new Vector3(mousedownpos.x, mousedownpos.y, objscreenpoint.z));
        objPrevWorldPos = transform.position;
    }

    void OnMouseUp()
    {
        // Debug.Log($"Mouse Up {Mouse.current.position.value}");
        var mp = Mouse.current.position.value;
        var desiredPos = objPrevWorldPos + Camera.main.ScreenToWorldPoint(new Vector3(mp.x, mp.y, objscreenpoint.z)) - mouseworldpos;
        transform.position = Geometry.SweptConvexHull2D(dilationCache, transform.position, desiredPos);
        mousedownpos = Vector2.positiveInfinity;
    }

    void OnMouseExit()
    {
        // Debug.Log($"Mouse Exit {Mouse.current.position.value}");
    }
    void Update()
    {
        if (float.IsFinite(mousedownpos.x))
        {
            var mp = Mouse.current.position.value;
            var d = mp - mousedownpos;
            var desiredPos = objPrevWorldPos + Camera.main.ScreenToWorldPoint(new Vector3(mp.x, mp.y, objscreenpoint.z)) - mouseworldpos;
            transform.position = Geometry.SweptConvexHull2D(dilationCache, transform.position, desiredPos);
        }
    }
}