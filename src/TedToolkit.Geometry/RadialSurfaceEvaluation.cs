// Adapts the analytic surface partials in SolidCore's eval/surface.rs.

namespace TedToolkit.Geometry;

internal static class RadialSurfaceEvaluation
{
    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Linear(
        Frame3d frame, double u, double v, double radiusAtOrigin, double slope) =>
        First(LinearJet(frame, u, v, radiusAtOrigin, slope, includeSecond: false));

    internal static SurfaceDerivatives3d LinearJet(Frame3d frame, double u, double v, double radiusAtOrigin,
        double slope, bool includeSecond = true, double? radialRate = null) =>
        Evaluate(frame, u, v, radiusAtOrigin + slope * v, v, radialRate ?? slope, 1, 0, 0, includeSecond);

    internal static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Circular(
        Frame3d frame, double u, double v, double majorRadius, double minorRadius, double phase) =>
        First(CircularJet(frame, u, v, majorRadius, minorRadius, phase, includeSecond: false));

    internal static SurfaceDerivatives3d CircularJet(Frame3d frame, double u, double v, double majorRadius,
        double minorRadius, double phase, bool includeSecond = true)
    {
        var (sin, cos) = Math.SinCos(v + phase);
        var radialOffset = minorRadius * cos;
        var height = minorRadius * sin;
        return Evaluate(frame, u, v, majorRadius + radialOffset, height, -height, radialOffset,
            -radialOffset, -height, includeSecond);
    }

    internal static void ReadLinearPartials(Frame3d frame, double u, double v, double radiusAtOrigin, double slope,
        int order, Span<Vector3d> partials)
    {
        Linear(frame, u, v, radiusAtOrigin, slope);
        Span<Vector3d> radial = stackalloc Vector3d[4];
        ReadRadialBasis(frame, u, radial);
        var axial = frame.XAxis.Cross(frame.YAxis);
        var radius = radiusAtOrigin + slope * v;
        var index = 0;
        for (var i = 0; i <= order; i++)
        for (var j = i == 0 ? 1 : 0; j <= order - i; j++)
        {
            var basis = radial[i & 3];
            partials[index++] = j switch
            {
                0 => basis.Scale(radius),
                1 => basis.Scale(slope).Add(i == 0 ? axial : default),
                _ => default,
            };
        }
    }

    internal static void ReadCircularPartials(Frame3d frame, double u, double v, double majorRadius, double minorRadius,
        int order, Span<Vector3d> partials)
    {
        Circular(frame, u, v, majorRadius, minorRadius, 0);
        Span<Vector3d> radial = stackalloc Vector3d[4];
        ReadRadialBasis(frame, u, radial);
        var axial = frame.XAxis.Cross(frame.YAxis);
        var (sin, cos) = Math.SinCos(v);
        var x = minorRadius * cos;
        var y = minorRadius * sin;
        ReadOnlySpan<double> radius = [majorRadius + x, -y, -x, y, x];
        ReadOnlySpan<double> height = [y, x, -y, -x, y];
        var index = 0;
        for (var i = 0; i <= order; i++)
        for (var j = i == 0 ? 1 : 0; j <= order - i; j++)
        {
            var value = radial[i & 3].Scale(radius[j]);
            partials[index++] = i == 0 ? value.Add(axial.Scale(height[j])) : value;
        }
    }

    private static void ReadRadialBasis(Frame3d frame, double u, Span<Vector3d> radial)
    {
        var (sin, cos) = Math.SinCos(u);
        radial[0] = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
        radial[1] = frame.YAxis.Scale(cos).Subtract(frame.XAxis.Scale(sin));
        radial[2] = radial[0].Scale(-1);
        radial[3] = radial[1].Scale(-1);
    }

    private static SurfaceDerivatives3d Evaluate(Frame3d frame, double u, double v, double radius,
        double height, double radialRate, double axialRate, double radialAcceleration, double axialAcceleration, bool includeSecond)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));

        var (sin, cos) = Math.SinCos(u);
        var radial = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
        var tangent = frame.YAxis.Scale(cos).Subtract(frame.XAxis.Scale(sin));
        // SolidCore evaluates stored axes using their direct cross product, even for rounded frames.
        var axial = frame.XAxis.Cross(frame.YAxis);
        var point = frame.Origin.Along(axial, height).Along(radial, radius);
        var du = tangent.Scale(radius);
        var dv = axial.Scale(axialRate).Add(radial.Scale(radialRate));
        if (!point.IsFinite || !du.IsFinite || !dv.IsFinite)
            throw new ArithmeticException("The evaluated surface exceeds the finite coordinate range.");
        if (!includeSecond)
            return new(point, du, dv, default, default, default);
        return new(point, du, dv, radial.Scale(-radius), tangent.Scale(radialRate),
            radial.Scale(radialAcceleration).Add(axial.Scale(axialAcceleration)));
    }

    private static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) First(SurfaceDerivatives3d jet) =>
        (jet.Position, jet.DerivativeU, jet.DerivativeV);

    internal static void RequirePositiveRadius(double radius, string name)
    {
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(name);
    }
}
