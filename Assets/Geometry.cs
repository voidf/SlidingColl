using UnityEngine;
using System.Runtime.CompilerServices;
using System.Linq;
using System.Collections.Generic;
using Unity.VisualScripting;
// 计算几何规定使用标准极坐标系定义：x轴正方向为0°，逆时针为正
// 所有的多边形几何顶点应该以x轴逆时针旋转角度最小，按照逆时针旋转角度从小到大排序
public static class Geometry
{
    public static void DrawPolygon(List<Vector2> v, Color c, float t)
    {
#if UNITY_EDITOR
// Debug.Log($"BEGIN DR{c} {t}");
        for (int i = 0; i < v.Count; ++i)
        {
            int j = (i + 1) % v.Count;
            Debug.DrawLine(v[i], v[j], c, t);
            // Debug.Log($"DRAWLINE:{v[i]} {v[j]}");
        }
#endif
    }
    /* 膨胀算法，也叫闵可夫斯基和 */
    public static List<Vector2> Dilation2D(List<Vector2> a, List<Vector2> b)
    {
        List<Vector2> c = new();
        foreach (var bb in b)
            foreach (var aa in a)
                c.Add(aa + bb);
        return ConvexHull2D(c);
    }

    public static Vector2 SweptConvexHull2D(List<List<Vector2>> obstacles, Vector2 originalPos, Vector2 desiredPos)
    {
        Debug.DrawLine(originalPos, desiredPos, Color.green, 0.0f);
        var (d2, hitseg) = _SweptConvexHull2D(obstacles, originalPos, desiredPos, Vector4.positiveInfinity);
        if (float.IsInfinity(hitseg.x)) { }
        else
        {
            // Debug.LogWarning($"D2 {d2} {hitseg}");
            while (!Mathf.Approximately((d2 - desiredPos).sqrMagnitude, 0f))
            {
                Debug.DrawLine(originalPos, d2, Color.cyan, 0.2f);
                desiredPos = d2;
                (d2, hitseg) = _SweptConvexHull2D(obstacles, originalPos, desiredPos, hitseg);
                // Debug.LogWarning($"D2 {d2} {hitseg}");
            }
        }
        Debug.DrawLine(originalPos, d2, Color.blue, 0.2f);
        return d2;
    }
    public const float EPS = 1e-4f;
    /* 凸包 slide and collide，基于闵可夫斯基和，要求多边形点顺序为逆时针，这个算法需要一直循环直到稳定 */
    static (Vector2, Vector4) _SweptConvexHull2D(List<List<Vector2>> obstacles, Vector2 originalPos, Vector2 desiredPos, Vector4 prevHitSeg)
    {
        Vector2 nearestHit = Vector2.positiveInfinity;
        float hitDistance = float.PositiveInfinity;
        Vector4 hitSegment = Vector4.zero;
        Vector4 desiredTest = new(originalPos.x, originalPos.y, desiredPos.x, desiredPos.y);
        Vector2 direction = desiredPos - originalPos;
        Vector2 hitEdgeNorm = Vector2.zero;
        // 1. 先找最近的碰撞
        foreach (var o in obstacles)
        {
            for (int i = 0; i < o.Count; ++i)
            {
                int j = (i + 1) % o.Count;
                var testSegment = new Vector4(o[i].x, o[i].y, o[j].x, o[j].y);
                if (testSegment == prevHitSeg) continue;
                var TMPhitEdgeNorm = new Vector2(o[j].y - o[i].y, o[i].x - o[j].x); // Ey, -Ex 逆时针枚举边的情况下，法线是顺时针旋转90°
                if (Vector2.Dot(direction, TMPhitEdgeNorm) >= 0) // 不考虑从内到外的碰撞，这种情况下应该让图形直接穿到外表面去
                    continue;
                var c = Segment2DCollideTest(testSegment, desiredTest);
                var hd = (c - originalPos).sqrMagnitude;
                if (hd < hitDistance)
                {
                    hitDistance = hd;
                    nearestHit = c;
                    hitSegment = testSegment;
                    hitEdgeNorm = TMPhitEdgeNorm;
                }
            }
        }
        Debug.DrawLine(new Vector2(hitSegment.x, hitSegment.y), new Vector2(hitSegment.z, hitSegment.w), Color.red, 0.1f);
        if (float.IsInfinity(hitDistance))
            return (desiredPos, Vector4.positiveInfinity);
        Vector2 punishVec;

        // 2. 让点滑过去

        var ext = desiredPos - nearestHit; // 超出交点部分的移动向量
        var edgeNormNormalized = hitEdgeNorm.normalized;
        var dotRes = Vector2.Dot(ext, edgeNormNormalized);
        punishVec = edgeNormNormalized * -dotRes;
        var p1 = desiredPos + punishVec; // 在线段上找一个不带法向分量的最大可能的移动点p1，如果最终这个点在线段上，p1就是解
        // Debug.Log($"DX:{hitSegment.z-hitSegment.x} DY:{hitSegment.w-hitSegment.y}");
        // Debug.Log($"DT:{desiredTest} hitSeg{hitSegment} p1{p1} ext{ext} dotRes{dotRes} PunishV{punishVec} hitEdgeNorm{hitEdgeNorm} ENorm{edgeNormNormalized} onseg:{IsOnSegment2OnlyByDot(hitSegment, p1)}");
        Vector2 res = p1;

        // if (!IsOnSegment2OnlyByDot(hitSegment, p1)) // 如果不在线段上，找离p1最近的端点，这个端点就是解
        // {
        //     // Debug.Log($"Not in Seg {hitSegment} {p1}");
        //     if (
        //         (p1 - new Vector2(hitSegment.x, hitSegment.y)).sqrMagnitude <
        //         (p1 - new Vector2(hitSegment.z, hitSegment.w)).sqrMagnitude
        //     )
        //         res = new Vector2(hitSegment.x, hitSegment.y);
        //     else
        //         res = new Vector2(hitSegment.z, hitSegment.w);
        // }
        // else
        // {
        //     res = p1;
        // }
        // 3. 如果有prevHitSeg，则也应该落在prevHitSeg上
        if (float.IsFinite(prevHitSeg.x))
        {
            var c = Segment2DCollideTest(prevHitSeg, hitSegment);
            if (float.IsFinite(c.x) && (c - originalPos).sqrMagnitude < (res - originalPos).sqrMagnitude)
            {
                res = c;
            }
        }
        return (res + edgeNormNormalized * EPS, hitSegment);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsOnSegment2(Vector4 segment, Vector2 point, float epsilon = 1e-6f)
    {
        // 检查共线性（叉积为0）
        Vector2 AP = point - new Vector2(segment.x, segment.y);
        Vector2 AB = new Vector2(segment.z, segment.w) - new Vector2(segment.x, segment.y);
        float cross = Cross2D(AP, AB);

        if (Mathf.Abs(cross) > epsilon)
            return false; // 不共线

        // 检查点P是否在A与B之间
        float dot = Vector2.Dot(AP, AB);
        if (dot < 0)
            return false; // 点P在A点外侧

        if (dot > AB.sqrMagnitude)
            return false; // 点P在B点外侧

        return true; // 点在AB线段上
    }

    // 如果你确定它在直线segment上，用这个即可
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsOnSegment2OnlyByDot(Vector4 segment, Vector2 point)
    {
        Vector2 AP = point - new Vector2(segment.x, segment.y);
        Vector2 AB = new Vector2(segment.z, segment.w) - new Vector2(segment.x, segment.y);
        // 检查点P是否在A与B之间
        float dot = Vector2.Dot(AP, AB);
        if (dot < 0)
            return false; // 点P在A点外侧

        if (dot > AB.sqrMagnitude)
            return false; // 点P在B点外侧

        return true; // 点在AB线段上
    }

    /* 线段求交检测，(起始点x,起始点y,终点x,终点y)，取世界坐标，返回交点位置，如果不相交返回Vector2.positiveInfinity */
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector2 Segment2DCollideTest(Vector4 a, Vector4 b)
    {
        // 线段a: (x1,y1)->(x2,y2), 线段b: (x3,y3)->(x4,y4)
        float x1 = a.x, y1 = a.y;
        float x2 = a.z, y2 = a.w;
        float x3 = b.x, y3 = b.y;
        float x4 = b.z, y4 = b.w;

        float denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);

        // 平行或重合
        if (Mathf.Abs(denom) < Mathf.Epsilon)
            return Vector2.positiveInfinity;

        float t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom;
        float u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom;

        // 检测相交点是否在线段内
        if (t >= 0 && t <= 1 && u >= 0 && u <= 1)
        {
            float ix = x1 + t * (x2 - x1);
            float iy = y1 + t * (y2 - y1);
            return new Vector2(ix, iy);
        }

        // 不相交
        return Vector2.positiveInfinity;
    }
    // 要求逆时针序
    public static readonly Vector2[] square_offset = {
        new Vector2(0.5f,0.5f),
        new Vector2(-0.5f,0.5f),
        new Vector2(-0.5f,-0.5f),
        new Vector2(0.5f,-0.5f),
    };

    public static readonly Vector2[] triangle_offset = {
        new Vector2(0,0.5773502691896257f), // sqrt(3)/3
        new Vector2(-0.5f,-0.28867513459481287f), // -sqrt(3)/6
        new Vector2(0.5f,-0.28867513459481287f),
    };

    // 计算凸包 (Graham扫描法)
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static List<Vector2> ConvexHull2D(List<Vector2> points)
    {
        points.Sort((p1, p2) => p1.x != p2.x ? p1.x.CompareTo(p2.x) : p1.y.CompareTo(p2.y));

        List<Vector2> lower = new List<Vector2>();
        foreach (var p in points)
        {
            while (lower.Count >= 2 && Cross2D(lower[lower.Count - 2], lower[lower.Count - 1], p) <= 0)
                lower.RemoveAt(lower.Count - 1);
            lower.Add(p);
        }

        List<Vector2> upper = new List<Vector2>();
        for (int i = points.Count - 1; i >= 0; i--)
        {
            Vector2 p = points[i];
            while (upper.Count >= 2 && Cross2D(upper[upper.Count - 2], upper[upper.Count - 1], p) <= 0)
                upper.RemoveAt(upper.Count - 1);
            upper.Add(p);
        }

        lower.RemoveAt(lower.Count - 1);
        upper.RemoveAt(upper.Count - 1);
        lower.AddRange(upper);
        return lower;
    }

    // 用叉积排序为逆时针顺序的凸多边形
    public static List<Vector2> SortCCW(List<Vector2> points)
    {
        if (points.Count < 3)
            return points;

        // 找到最下面、最左侧的点作为基准
        points.Sort((a, b) =>
            a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x));

        Vector2 origin = points[0];

        // 根据与origin的极角排序
        points.Sort(1, points.Count - 1, new CCWComparer(origin));

        return points;
    }

    private class CCWComparer : IComparer<Vector2>
    {
        private Vector2 origin;
        public CCWComparer(Vector2 origin) { this.origin = origin; }
        public int Compare(Vector2 a, Vector2 b)
        {
            float cross = Cross2D(origin, a, b);
            if (Mathf.Approximately(cross, 0))
            {
                // 共线时，距离近的点优先
                float distA = (a - origin).sqrMagnitude;
                float distB = (b - origin).sqrMagnitude;
                return distA.CompareTo(distB);
            }
            return cross > 0 ? -1 : 1; // cross>0则a在b的前面（逆时针）
        }
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]

    public static float Cross2D(Vector2 O, Vector2 A, Vector2 B)
    {
        return (A.x - O.x) * (B.y - O.y) - (A.y - O.y) * (B.x - O.x);
    }


    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector2 ToPolarCoordRadian(in Vector2 cartesianCoord)
    {
        var d = Mathf.Atan2(cartesianCoord.y, cartesianCoord.x);
        // if (d < 0) d += Mathf.PI * 2;
        return new Vector2(cartesianCoord.magnitude, d);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector2 ToPolarCoordAngle(in Vector2 cartesianCoord)
    {
        var d = Mathf.Atan2(cartesianCoord.y, cartesianCoord.x);
        // if (d < 0) d += Mathf.PI * 2;
        return new Vector2(cartesianCoord.magnitude, d * 180f / Mathf.PI);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector2 ToCartesianCoordRadian(in Vector2 polarCoord) => new(
        polarCoord.x * Mathf.Cos(polarCoord.y),
        polarCoord.x * Mathf.Sin(polarCoord.y)
    );

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Vector2 ToCartesianCoordAngle(in Vector2 polarCoord) => new(
        polarCoord.x * Mathf.Cos(polarCoord.y * Mathf.PI / 180f),
        polarCoord.x * Mathf.Sin(polarCoord.y * Mathf.PI / 180f)
    );

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float Cross2D(in Vector2 l, in Vector2 r) => l.x * r.y - l.y * r.x;
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsInPolygon(in Vector2[] pivots, in Vector2 p)
    {
        bool res = false;
        Vector2 j = pivots.Last();
        foreach (Vector2 i in pivots)
        {
            if ((i.y < p.y && j.y >= p.y || j.y < p.y && i.y >= p.y) && (i.x <= p.x || j.x <= p.x))
                res ^= i.x + (p.y - i.y) / (j.y - i.y) * (j.x - i.x) < p.x;
            j = i;
        }
        return res;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static bool IsInRect(float w, float h, Vector2 rectCenter, Vector2 testPos)
    {
        var delta = testPos - rectCenter;
        return Mathf.Abs(delta.x) < w / 2 && Mathf.Abs(delta.y) < h / 2;
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void CalcPivots(ref Vector2[] cf_pivots, in Vector2[] c_pivots_offset, Transform tf)
    {
        for (int i = 0; i < c_pivots_offset.Length; ++i)
        {
            Vector2 x = c_pivots_offset[i] * (Vector2)tf.localScale;
            var p = Geometry.ToPolarCoordRadian(x);
            p.y += tf.rotation.eulerAngles.z * Mathf.PI / 180f;
            cf_pivots[i] = Geometry.ToCartesianCoordRadian(p) + (Vector2)tf.position;
        }
        // for (int i = 0; i < c_pivots_offset.Length; ++i)
        // Debug.DrawLine(cf_pivots[i], cf_pivots[(i + 1) % cf_pivots.Length], Color.cyan, 0.02f);
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]

    public static float EaseOutBounce(float x)
    {
        const float n1 = 7.5625f;
        const float d1 = 2.75f;
        if (x < 1 / d1)
        {
            return n1 * x * x;
        }
        else if (x < 2 / d1)
        {
            return n1 * (x -= 1.5f / d1) * x + 0.75f;
        }
        else if (x < 2.5 / d1)
        {
            return n1 * (x -= 2.25f / d1) * x + 0.9375f;
        }
        else
        {
            return n1 * (x -= 2.625f / d1) * x + 0.984375f;
        }
    }
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float EaseInCubic(float x) => x * x * x;

}