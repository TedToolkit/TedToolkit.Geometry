// Adapts the model-space angle and circumcentre calculations in SolidCore's mesher/shape.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal static class TriangleShapeGeometry
{
    internal static double Angle(Point3d origin, Point3d first, Point3d second) =>
        first.OffsetFrom(origin).TryNormalizeDirection(out var a) && second.OffsetFrom(origin).TryNormalizeDirection(out var b)
            ? a.AngleTo(b) : 0;

    internal static bool TryCircumcenter(Point3d a, Point3d b, Point3d c, double tolerance,
        out Point3d center, out double radius, out double weightB, out double weightC)
    {
        center = default;
        radius = weightB = weightC = 0;
        var ab = b.OffsetFrom(a);
        var ac = c.OffsetFrom(a);
        var scale = Math.Max(ab.MaximumMagnitude, ac.MaximumMagnitude);
        if (!(scale > 0) || !double.IsFinite(scale))
            return false;

        ab = ab.Divide(scale);
        ac = ac.Divide(scale);
        var twiceArea = ab.Cross(ac).Length;
        var lengthFloor = (tolerance / scale) * .001;
        if (!(twiceArea * .5 > lengthFloor * lengthFloor))
            return false;

        // Solve the two equidistance equations in the scaled triangle plane.
        var ab2 = ab.LengthSquared;
        var ac2 = ac.LengthSquared;
        var dot = ab.Dot(ac);
        var det = 2 * twiceArea * twiceArea;
        weightB = ac2 * (ab2 - dot) / det;
        weightC = ab2 * (ac2 - dot) / det;
        var offset = ab.Scale(weightB).Add(ac.Scale(weightC)).Scale(scale);
        center = a.Along(offset, 1);
        radius = offset.Length;
        return center.IsFinite && double.IsFinite(radius) && double.IsFinite(weightB) && double.IsFinite(weightC);
    }
}
