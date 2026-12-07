// Adapts the leader and radius enclosures in SolidCore's blend/fillet_section/certificate.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed partial class CurveTaylorSpan
{
    private readonly RoundedSplineControl[][] _derivatives;
    private readonly Interval _width;
    internal ParameterInterval Domain { get; }

    private CurveTaylorSpan(ParameterInterval domain, RoundedSplineControl[] controls)
    {
        Domain = domain;
        _width = (Interval)domain.Max - domain.Min;
        _derivatives = new RoundedSplineControl[Math.Min(IntervalTaylor.Count, controls.Length)][];
        _derivatives[0] = controls;
        for (var k = 1; k < _derivatives.Length; k++)
        {
            var previous = _derivatives[k - 1];
            var level = new RoundedSplineControl[previous.Length - 1];
            var scale = (Interval)level.Length / (_width * k);
            for (var i = 0; i < level.Length; i++)
                level[i] = RoundedSplineControl.Scale(Subtract(previous[i + 1], previous[i]), scale);
            _derivatives[k] = level;
        }
    }

    internal static CurveTaylorSpan OnUnitInterval(RoundedSplineControl[] controls) => new(new(0, 1), controls);

    internal static CurveTaylorSpan[] Read(ICurve3d curve, ParameterInterval range, Point3d origin, int continuity,
        bool includeEndpointSpans = false)
    {
        var shift = Vector.From(origin);
        return curve switch
        {
            LineSegment3d line => [new(new(curve.DomainStart, curve.DomainEnd),
                [Weighted(Vector.From(line.Start) - shift, 1), Weighted(Vector.From(line.End) - shift, 1)])],
            BSplineCurve spline => ReadSpline(spline.Degree, spline.Knots, range, continuity,
                i => Weighted(Vector.From(spline.ControlPoints[i]) - shift, spline.Weights.IsEmpty ? 1 : spline.Weights[i]),
                includeEndpointSpans),
            HomogeneousBSplineCurve spline => ReadSpline(spline.Degree, spline.Knots, range, continuity,
                i =>
                {
                    var value = spline.ControlPoints[i];
                    var point = Vector.From(value.Numerator) - shift * value.Weight;
                    return new(point.X, point.Y, point.Z, value.Weight);
                }, includeEndpointSpans),
            _ => [],
        };
    }

    internal static CurveTaylorSpan[] ReadSeeds(ICurve2d seed, ParameterInterval range, int continuity = -1)
    {
        var curve = seed switch
        {
            BSplineCurve2d polynomial => polynomial.EmbeddedCurve,
            HomogeneousBSplineCurve2d rational => rational.EmbeddedCurve,
            _ => null,
        };
        return curve is null ? [] : ReadSpline(curve.Degree, curve.Knots, range, continuity, i =>
        {
            var value = curve.ControlPoints[i];
            return new(value.Numerator.X, value.Numerator.Y, value.Numerator.Z, value.Weight);
        }, includeEndpointSpans: true);
    }

    private static CurveTaylorSpan[] ReadSpline(int degree, ReadOnlySpan<double> knots, ParameterInterval range,
        int continuity, Func<int, RoundedSplineControl> read, bool includeEndpointSpans = false)
    {
        var first = SplineBasis.FindSpan(knots, degree, range.Min, includeEndpointSpans ? SplineKnotSide.Left : SplineKnotSide.Right);
        var last = SplineBasis.FindSpan(knots, degree, range.Max, includeEndpointSpans ? SplineKnotSide.Right : SplineKnotSide.Left);
        var current = new RoundedSplineControl[degree + 1];
        var spans = new List<CurveTaylorSpan>();
        var previous = first;
        for (var k = first; k <= last; k++)
        {
            var start = knots[k];
            var end = knots[k + 1];
            if (!(end > start))
                continue;
            if (k > first && start > range.Min && start < range.Max && degree - (k - previous) < continuity)
                return [];
            previous = k;
            for (var i = 0; i < current.Length; i++)
                current[i] = read(k - degree + i);
            var controls = BSplineSurface.ExtractAxis(current, degree + 1, 1, k - degree, knots, start, end, true);
            spans.Add(new(new(start, end), controls));
        }
        return spans.ToArray();
    }

    internal bool TryRead(Interval s0, Interval s1, out IntervalTaylorVector curve)
    {
        if (_conic is { } conic)
            return TryReadConic(conic, s0.Hull(s1), out curve);
        curve = default;
        var u0 = (s0 - Domain.Min) / _width;
        var u1 = (s1 - Domain.Min) / _width;
        IntervalTaylor x = default;
        IntervalTaylor y = default;
        IntervalTaylor z = default;
        IntervalTaylor w = default;
        for (var k = 0; k < _derivatives.Length; k++)
        {
            var h = Enclose(_derivatives[k], u0, u1);
            x[k] = h.X;
            y[k] = h.Y;
            z[k] = h.Z;
            w[k] = h.Weight;
        }
        if (!(w[0].Low > 0 || w[0].High < 0))
            return false;
        curve = new IntervalTaylorVector(x, y, z) / w;
        return curve.Read(0).IsFinite;
    }

    internal bool TryReadPoint(Interval s0, Interval s1, out Vector point)
    {
        if (_conic is { } conic)
        {
            var success = TryReadConic(conic, s0.Hull(s1), out var value);
            point = value.Read(0);
            return success;
        }
        point = default;
        var h = Enclose(_derivatives[0], (s0 - Domain.Min) / _width, (s1 - Domain.Min) / _width);
        if (!(h.Weight.Low > 0 || h.Weight.High < 0))
            return false;
        point = new Vector(h.X, h.Y, h.Z) / h.Weight;
        return point.IsFinite;
    }

    internal bool TryReadFirstJet(Interval lower, Interval upper, out Vector point, out Vector derivative)
    {
        if (_conic is { } conic)
        {
            var success = TryReadConic(conic, lower.Hull(upper), out var jet);
            point = jet.Read(0);
            derivative = jet.Read(1);
            return success && derivative.IsFinite;
        }
        point = default;
        derivative = default;
        var u = (lower - Domain.Min) / _width;
        var v = (upper - Domain.Min) / _width;
        var h = Enclose(_derivatives[0], u, v);
        if (!(h.Weight.Low > 0 || h.Weight.High < 0))
            return false;
        point = new Vector(h.X, h.Y, h.Z) / h.Weight;
        if (_derivatives.Length > 1)
        {
            var rate = Enclose(_derivatives[1], u, v);
            derivative = (new Vector(rate.X, rate.Y, rate.Z) - point * rate.Weight) / h.Weight;
        }
        return point.IsFinite && derivative.IsFinite;
    }

    private static RoundedSplineControl Enclose(RoundedSplineControl[] controls, Interval u0, Interval u1)
    {
        if (controls.Length == 1)
            return controls[0];
        Span<RoundedSplineControl> work = controls.Length <= 32
            ? stackalloc RoundedSplineControl[controls.Length] : new RoundedSplineControl[controls.Length];
        RoundedSplineControl hull = default;
        var count = u0 == u1 ? 1 : controls.Length;
        for (var k = 0; k < count; k++)
        {
            controls.CopyTo(work);
            for (var n = work.Length - 1; n > 0; n--)
            {
                var fraction = n > k ? u0 : u1;
                for (var i = 0; i < n; i++)
                    work[i] = RoundedSplineControl.Add(work[i], RoundedSplineControl.Scale(Subtract(work[i + 1], work[i]), fraction));
            }
            var value = work[0];
            hull = k == 0 ? value : new(hull.X.Hull(value.X), hull.Y.Hull(value.Y), hull.Z.Hull(value.Z), hull.Weight.Hull(value.Weight));
        }
        return hull;
    }

    private static RoundedSplineControl Weighted(Vector point, Interval weight) =>
        new(point.X * weight, point.Y * weight, point.Z * weight, weight);

    private static RoundedSplineControl Subtract(RoundedSplineControl a, RoundedSplineControl b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.Weight - b.Weight);
}
