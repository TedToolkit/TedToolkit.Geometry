// Adapts ball_triangle_patch in SolidCore's blend/blend_corner/ball.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Builds the exact spherical triangle bounded by the minor great-circle arcs through three directions.</summary>
    /// <param name="center">The finite sphere center.</param>
    /// <param name="radius">The finite positive sphere radius.</param>
    /// <param name="poleDirection">The direction to the vertex collapsed along V equal to zero.</param>
    /// <param name="startDirection">The direction at U equal to zero on the opposite boundary.</param>
    /// <param name="endDirection">The direction at U equal to one on the opposite boundary.</param>
    /// <param name="surface">The rational patch of degree (4, 2) on a unit square, on success.</param>
    /// <returns>False when the directions are invalid or the projected far side cannot use a single quadratic arc.</returns>
    /// <exception cref="ArgumentException">The center is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius is nonpositive or nonfinite.</exception>
    public static bool TryCreateSphericalTriangle(Point3d center, double radius, Vector3d poleDirection,
        Vector3d startDirection, Vector3d endDirection, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        if (!center.IsFinite)
            throw new ArgumentException("The sphere center must be finite.", nameof(center));
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        surface = null;
        if (!poleDirection.TryNormalizeDirection(out var pole) || !startDirection.TryNormalizeDirection(out var start) ||
            !endDirection.TryNormalizeDirection(out var end) || !TryReadStereographicArc(pole, start, end, out var frame))
            return false;

        var antipode = pole.Scale(-1);
        var first = frame.Project(start);
        var last = frame.Project(end);
        var atCenter = frame.CircleCenter;
        var a = first.OffsetFrom(atCenter).Divide(frame.CircleRadius);
        var b = last.OffsetFrom(atCenter).Divide(frame.CircleRadius);
        var sum = 1 + a.Dot(b);
        if (!(sum > 1e-6))
            return false;
        var weight = Math.Sqrt(sum / 2);
        var middle = atCenter.Along(a.Add(b), frame.CircleRadius / sum);

        // A rational quadratic arc in the projection plane, scaled by V. The
        // homogeneous inverse projection uses pairwise products of this (2, 1) net.
        Span<Vector3d> source =
        [
            new(0, 0, 1), new(first.X, first.Y, 1),
            new(0, 0, weight), new(weight * middle.X, weight * middle.Y, weight),
            new(0, 0, 1), new(last.X, last.Y, 1),
        ];
        Span<Point3d> controls = stackalloc Point3d[15];
        Span<double> weights = stackalloc double[15];
        Span<double> uBlend = stackalloc double[3];
        Span<double> vBlend = stackalloc double[2];
        var tip = center.Along(pole, radius);
        for (var u = 0; u <= 4; u++)
        {
            var uFirst = SplineControlNet.FillProductWeights(2, 2, u, uBlend, out var uCount);
            for (var v = 0; v <= 2; v++)
            {
                var vFirst = SplineControlNet.FillProductWeights(1, 1, v, vBlend, out var vCount);
                var projected = default(Vector3d);
                var denominator = 0d;
                for (var i = 0; i < uCount; i++)
                for (var j = 0; j < vCount; j++)
                {
                    var row = uFirst + i;
                    var column = vFirst + j;
                    var p = source[row * 2 + column];
                    var q = source[(u - row) * 2 + v - column];
                    var blend = uBlend[i] * vBlend[j];
                    var square = p.X * q.X + p.Y * q.Y;
                    var ww = p.Z * q.Z;
                    projected = projected.Add(new Vector3d(p.X * q.Z + p.Z * q.X, p.Y * q.Z + p.Z * q.Y,
                        square - ww).Scale(blend));
                    denominator += (square + ww) * blend;
                }
                if (!(denominator > 1e-12 && double.IsFinite(denominator)))
                    return false;
                var local = projected.Divide(denominator);
                var direction = frame.X.Scale(local.X).Add(frame.Y.Scale(local.Y)).Add(antipode.Scale(local.Z));
                var point = v == 0 ? tip : center.Along(direction, radius);
                if (!point.IsFinite)
                    return false;
                controls[u * 3 + v] = point;
                weights[u * 3 + v] = denominator;
            }
        }

        var patch = new BSplineSurface(4, 2, controls, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
        if (!patch.LiesOnAnalyticSupport(new SphereSurface3d(Frame3d.Identity.Translate(center.OffsetFrom(default)), radius)) ||
            patch.Evaluate(0, 1) == tip || patch.Evaluate(1, 1) == tip || patch.Evaluate(0, 1) == patch.Evaluate(1, 1))
            return false;
        surface = patch;
        return true;
    }

    private readonly record struct StereographicArc(Vector3d X, Vector3d Y, Vector3d Antipode, Point3d CircleCenter, double CircleRadius)
    {
        public Point3d Project(Vector3d direction)
        {
            var denominator = 1 - direction.Dot(Antipode);
            return new(direction.Dot(X) / denominator, direction.Dot(Y) / denominator, 0);
        }
    }

    private static bool TryReadStereographicArc(Vector3d pole, Vector3d start, Vector3d end, out StereographicArc arc)
    {
        arc = default;
        var antipode = pole.Scale(-1);
        if (!start.Subtract(antipode.Scale(start.Dot(antipode))).TryNormalizeDirection(out var x) ||
            !start.Cross(end).TryNormalizeDirection(out var normal) || !start.Add(end).TryNormalizeDirection(out var mid))
            return false;
        var y = antipode.Cross(x);
        var z = normal.Dot(antipode);
        if (Math.Abs(z) <= 1e-12 || 1 - start.Dot(antipode) <= 1e-12 ||
            1 - end.Dot(antipode) <= 1e-12 || 1 - mid.Dot(antipode) <= 1e-12)
            return false;
        var origin = new Point3d(-normal.Dot(x) / z, -normal.Dot(y) / z, 0);
        var circle = new StereographicArc(x, y, antipode, origin, double.Hypot(1, origin.OffsetFrom(default).Length));
        var first = circle.Project(start).OffsetFrom(origin);
        var last = circle.Project(end).OffsetFrom(origin);
        if (!(circle.Project(mid).OffsetFrom(origin).Dot(first.Add(last)) > 0))
            return false;
        arc = circle;
        return true;
    }
}
