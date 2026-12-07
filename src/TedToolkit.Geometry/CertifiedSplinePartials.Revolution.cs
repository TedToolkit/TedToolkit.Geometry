// Adapts SolidCore's revolved cases in eval/collapse.rs and eval/spline.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal static bool TryEvaluateRevolution(PlacedRevolutionSurface3d surface, double parameter, double angle,
        SplineKnotSide side, double reach, Span<Partial> partials, out SurfaceSingularDirections collapsed, out bool reflected,
        SurfaceSingularDirections axes = SurfaceSingularDirections.Both, ParameterInterval? profileRange = null)
    {
        collapsed = SurfaceSingularDirections.None;
        reflected = false;
        if (!RevolutionMap.TryCreate(surface.Placement, out var map))
            return false;

        var profile = surface.Profile;
        var degree = profile switch
        {
            BSplineCurve spline => spline.Degree,
            HomogeneousBSplineCurve spline => spline.Degree,
            LineSegment3d => 1,
            _ => -1,
        };
        if (degree < 0)
            return false;
        ReadOnlySpan<double> knots = profile switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => [0, 0, 1, 1],
        };
        var count = knots.Length - degree - 1;
        Span<Control> controls = count <= 32 ? stackalloc Control[count] : new Control[count];
        ReadProfileControls(profile, controls);

        var profileAxis = surface.ProfileParameterFirst ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;
        var angularAxis = surface.ProfileParameterFirst ? SurfaceSingularDirections.V : SurfaceSingularDirections.U;
        var distance = ScaledNumber.From(reach);
        var result = SurfaceSingularDirections.None;
        if ((axes & profileAxis) != 0)
        {
            if (!TryReadRange(knots, degree, profileRange, out var start, out var end, out var first, out var last) ||
                !TryClassifyRow(controls[first..(last + 1)], knots, degree, first, start, end, distance, map.Stretch,
                    map.Shrink, out var profileCollapsed))
                return false;
            if (profileCollapsed)
                result = profileAxis;
        }
        if ((axes & angularAxis) == 0)
        {
            collapsed = result;
            return true;
        }

        Span<Partial> meridian = stackalloc Partial[Count];
        if (!TryEvaluateProfile(controls, knots, degree, parameter, side, partials.IsEmpty ? 0 : Order, meridian))
            return false;
        var axis = ScaledVector3d.From(surface.UnitAxis);
        var origin = ScaledVector3d.From(surface.AxisOrigin.OffsetFrom(default));
        var point = meridian[0];
        var delta = point.Value.Subtract(origin);
        var radius = delta.Subtract(axis.Scale(axis.Dot(delta))).Length;
        var radiusError = Grow(point.Error.Add(Roundoff(point.Value.Length.Add(origin.Length), 32)), 8);
        var angularCollapsed = radius.MagnitudeWithin(radiusError) ||
            Grow(radius.Add(radiusError).Multiply(map.Stretch).Multiply(ScaledNumber.From(2)), 8).MagnitudeWithin(distance);
        collapsed = result | (angularCollapsed ? angularAxis : SurfaceSingularDirections.None);
        reflected = map.Reflected;
        if (partials.IsEmpty)
            return true;

        meridian[0] = new(delta, Grow(point.Error.Add(Roundoff(point.Value.Length.Add(origin.Length), 2)), 8));
        RotateProfilePartials(meridian, axis, angle, map, surface.ProfileParameterFirst, partials);
        return true;
    }

    private static void ReadProfileControls(ICurve3d profile, Span<Control> controls)
    {
        switch (profile)
        {
            case BSplineCurve spline:
                var weights = spline.Weights;
                var points = spline.ControlPoints;
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = Control.FromCartesian(points[i], weights.IsEmpty ? 1 : weights[i]);
                break;
            case HomogeneousBSplineCurve spline:
                var homogeneous = spline.ControlPoints;
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = Control.FromHomogeneous(homogeneous[i]);
                break;
            case LineSegment3d line:
                controls[0] = Control.FromCartesian(line.Start, 1);
                controls[1] = Control.FromCartesian(line.End, 1);
                break;
        }
    }

    private static bool TryEvaluateProfile(ReadOnlySpan<Control> controls, ReadOnlySpan<double> knots, int degree,
        double parameter, SplineKnotSide side, int order, Span<Partial> projected)
    {
        var count = degree + 1;
        var first = SplineBasis.FindSpan(knots, degree, parameter, side) - degree;
        Span<Control> active = count <= 32 ? stackalloc Control[count] : new Control[count];
        Span<Control> work = count <= 32 ? stackalloc Control[count] : new Control[count];
        controls.Slice(first, count).CopyTo(active);
        Span<Control> derivatives = stackalloc Control[Count];
        derivatives.Clear();
        var last = Math.Min(order, degree);
        for (var i = 0; i <= last; i++)
        {
            var length = count - i;
            active[..length].CopyTo(work);
            derivatives[Index(i, 0)] = Evaluate(work[..length], knots, first, degree, i, parameter);
            if (i < last)
                Differentiate(active, length - 1, 1, knots, first, degree, i + 1);
        }
        return Project(derivatives, projected, curve: true, maximumOrder: order);
    }

    private static void RotateProfilePartials(ReadOnlySpan<Partial> profile, ScaledVector3d axis, double angle,
        RevolutionMap map, bool profileFirst, Span<Partial> result)
    {
        var trig = Math.SinCos(angle);
        var sin = ScaledNumber.From(trig.Sin);
        var cos = ScaledNumber.From(trig.Cos);
        result[0] = default;
        for (var i = 0; i <= Order; i++)
        {
            var (value, error) = profile[Index(i, 0)];
            var axial = axis.Scale(axis.Dot(value));
            var rotated = axial.Add(value.Subtract(axial).Scale(cos)).Add(axis.Cross(value).Scale(sin));
            var size = value.Length;
            for (var j = 0; j <= Order - i; j++)
            {
                if (j > 0)
                    rotated = axis.Cross(rotated);
                else if (i == 0)
                    continue;
                var turnError = error.Add(Roundoff(size, 24 + 8 * j));
                var bound = Grow(map.Stretch.Multiply(turnError.Add(Roundoff(rotated.Length, 8))), 16);
                result[profileFirst ? Index(i, j) : Index(j, i)] = new(map.Apply(rotated), bound);
            }
        }
    }

    private readonly record struct RevolutionMap(ScaledVector3d X, ScaledVector3d Y, ScaledVector3d Z,
        ScaledNumber Stretch, ScaledNumber Shrink, bool Reflected)
    {
        internal ScaledVector3d Apply(ScaledVector3d v) => X.Scale(v.X).Add(Y.Scale(v.Y)).Add(Z.Scale(v.Z));

        internal static bool TryCreate(Transform3d placement, out RevolutionMap map)
        {
            map = default;
            var x = ScaledVector3d.From(placement.XAxis);
            var y = ScaledVector3d.From(placement.YAxis);
            var z = ScaledVector3d.From(placement.ZAxis);
            var determinant = x.Dot(y.Cross(z));
            var detError = Roundoff(x.Length.Multiply(y.Length).Multiply(z.Length), 32);
            if (determinant.MagnitudeWithin(detError))
                return false;
            var rows = Max(AbsSum(x.X, y.X, z.X), Max(AbsSum(x.Y, y.Y, z.Y), AbsSum(x.Z, y.Z, z.Z)));
            var columns = Max(AbsSum(x.X, x.Y, x.Z), Max(AbsSum(y.X, y.Y, y.Z), AbsSum(z.X, z.Y, z.Z)));
            var stretch = Grow(rows.Multiply(columns).SquareRoot(), 12);
            var shrink = Absolute(determinant).Subtract(detError).Divide(stretch.Multiply(stretch))
                .Multiply(ScaledNumber.From(1 - Gamma(8)));
            map = new(x, y, z, stretch, shrink, determinant.Significand < 0);
            return true;
        }

        private static ScaledNumber AbsSum(ScaledNumber a, ScaledNumber b, ScaledNumber c) =>
            Absolute(a).Add(Absolute(b)).Add(Absolute(c));
    }
}
