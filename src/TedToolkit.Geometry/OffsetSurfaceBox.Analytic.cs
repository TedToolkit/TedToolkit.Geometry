// Encloses the radial surface formulas used by SolidCore's eval/surface.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class OffsetSurfaceBox
{
    private bool TryReadRadial(IntervalTaylorVector uv, bool requireNormal, out IntervalTaylorVector point,
        out IntervalTaylorVector normal)
    {
        return _basis switch
        {
            CylinderSurface3d cylinder => TryPlace(cylinder.Frame, uv.X, (Interval)cylinder.Radius, uv.Y,
                default, (Interval)1, requireNormal, out point, out normal),
            ConeSurface3d cone => TryPlace(cone.Frame, uv.X, (Interval)cone.RadiusAtOrigin + uv.Y * cone.Slope, uv.Y,
                (Interval)cone.Slope, (Interval)1, requireNormal, out point, out normal),
            SphereSurface3d sphere => TryReadCircular(sphere.Frame, uv, 0, sphere.Radius, requireNormal, out point, out normal),
            TorusSurface3d torus => TryReadCircular(torus.Frame, new(uv.X, uv.Y + (Interval)torus.TubeStartRadians, default),
                torus.MajorRadius, torus.MinorRadius, requireNormal, out point, out normal),
            _ => throw new InvalidOperationException("The offset basis does not have a radial chart."),
        };
    }

    private bool TryReadCircular(Frame3d frame, IntervalTaylorVector uv, double majorRadius, double minorRadius,
        bool requireNormal, out IntervalTaylorVector point, out IntervalTaylorVector normal)
    {
        point = normal = default;
        if (!uv.Y.TrySinCos(out var sine, out var cosine))
            return false;
        var radialOffset = cosine * minorRadius;
        var height = sine * minorRadius;
        return TryPlace(frame, uv.X, radialOffset + (Interval)majorRadius, height, default(IntervalTaylor) - height,
            radialOffset, requireNormal, out point, out normal);
    }

    private bool TryPlace(Frame3d frame, IntervalTaylor angle, IntervalTaylor radius, IntervalTaylor height,
        IntervalTaylor radialRate, IntervalTaylor heightRate, bool requireNormal,
        out IntervalTaylorVector point, out IntervalTaylorVector normal)
    {
        point = normal = default;
        if (!angle.TrySinCos(out var sine, out var cosine))
            return false;
        IntervalTaylorVector x = Vector.From(frame.XAxis);
        IntervalTaylorVector y = Vector.From(frame.YAxis);
        IntervalTaylorVector z = Vector.From(frame.XAxis).Cross(Vector.From(frame.YAxis));
        var radial = x * cosine + y * sine;
        point = (IntervalTaylorVector)(Vector.From(frame.Origin) - Vector.From(_origin)) + radial * radius + z * height;
        if (!point.Read(0).IsFinite)
            return false;
        if (!requireNormal)
            return true;
        // Cancel the magnitude of the signed radius from the cross product.
        // A box containing the apex or a pole cannot certify its offset normal.
        var sign = radius[0].Low > 0 ? 1 : radius[0].High < 0 ? -1 : 0;
        if (sign == 0)
            return false;
        var tangent = y * cosine - x * sine;
        var cross = tangent.Cross(radial * radialRate + z * heightRate);
        if (!TryUnitNormal(cross, out normal))
            return false;
        normal *= (Interval)sign;
        return true;
    }

    private static bool TryUnitNormal(IntervalTaylorVector cross, out IntervalTaylorVector normal)
    {
        normal = default;
        var squared = cross.SquaredLength();
        if (!(squared[0].Low > 0 && double.IsFinite(squared[0].High)))
            return false;
        normal = cross / squared.Sqrt();
        return normal.Read(0).IsFinite;
    }
}
