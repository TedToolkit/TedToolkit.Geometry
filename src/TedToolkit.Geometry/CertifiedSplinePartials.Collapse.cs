// Adapts the homogeneous isocurve classifier in SolidCore's eval/collapse.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal static bool TryClassify(Net source, Point2d point, double reach, SplineKnotSide sideU, SplineKnotSide sideV,
        out SurfaceSingularDirections directions) =>
        TryClassify(source, point, ScaledNumber.From(reach), sideU, sideV, out directions);

    private static bool TryClassify(Net source, Point2d point, ScaledNumber reach, SplineKnotSide sideU, SplineKnotSide sideV,
        out SurfaceSingularDirections directions)
    {
        directions = SurfaceSingularDirections.None;
        if (!TryClassifyAxis(source, alongU: true, point.Y, sideV, reach, null, out var u) ||
            !TryClassifyAxis(source, alongU: false, point.X, sideU, reach, null, out var v))
            return false;
        directions = (u ? SurfaceSingularDirections.U : SurfaceSingularDirections.None) |
                     (v ? SurfaceSingularDirections.V : SurfaceSingularDirections.None);
        return true;
    }

    internal static bool TryClassify(Net source, SurfaceParameterAxis axis, double fixedParameter, double reach,
        SplineKnotSide fixedSide, ParameterInterval? range, out bool collapsed)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        var alongU = axis == SurfaceParameterAxis.U;
        var fixedStart = alongU ? source.KnotsV[source.DegreeV] : source.KnotsU[source.DegreeU];
        var fixedEnd = alongU ? source.EndV : source.EndU;
        if (!(fixedParameter >= fixedStart && fixedParameter <= fixedEnd))
            throw new ArgumentOutOfRangeException(nameof(fixedParameter));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (fixedSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(fixedSide));
        if (range is { } interval && (!double.IsFinite(interval.Min) || !double.IsFinite(interval.Max) || interval.HasNegativeLength))
            throw new ArgumentOutOfRangeException(nameof(range));
        return TryClassifyAxis(source, alongU, fixedParameter, fixedSide, ScaledNumber.From(reach), range, out collapsed);
    }

    private static bool TryClassifyAxis(Net source, bool alongU, double across, SplineKnotSide side,
        ScaledNumber reach, ParameterInterval? range, out bool collapsed)
    {
        collapsed = false;
        var knots = alongU ? source.KnotsU : source.KnotsV;
        var acrossKnots = alongU ? source.KnotsV : source.KnotsU;
        var degree = alongU ? source.DegreeU : source.DegreeV;
        var acrossDegree = alongU ? source.DegreeV : source.DegreeU;
        if (!TryReadRange(knots, degree, range, out var start, out var end, out var first, out var last))
            return false;
        var firstAcross = SplineBasis.FindSpan(acrossKnots, acrossDegree, across, side) - acrossDegree;
        var length = last - first + 1;
        Span<Control> iso = length <= 32 ? stackalloc Control[length] : new Control[length];
        var width = acrossDegree + 1;
        Span<Control> work = width <= 32 ? stackalloc Control[width] : new Control[width];
        for (var i = 0; i < iso.Length; i++)
        {
            var along = first + i;
            for (var j = 0; j < width; j++)
            {
                var k = firstAcross + j;
                work[j] = alongU ? source.Read(along, k, default) : source.Read(k, along, default);
            }
            iso[i] = Evaluate(work, acrossKnots, firstAcross, acrossDegree, 0, across);
        }
        var one = ScaledNumber.From(1);
        return TryClassifyRow(iso, knots, degree, first, start, end, reach, one, one, out collapsed);
    }

    private static bool TryReadRange(ReadOnlySpan<double> knots, int degree, ParameterInterval? range,
        out double start, out double end, out int first, out int last)
    {
        start = knots[degree];
        end = knots[knots.Length - degree - 1];
        first = last = 0;
        if (range is { } interval)
        {
            start = Math.Max(start, interval.Min);
            end = Math.Min(end, interval.Max);
            if (start > end)
                return false;
        }
        // Bound the hull of the active spans that meet the range.
        var firstSpan = SplineBasis.FindSpan(knots, degree, start, SplineKnotSide.Right);
        last = start == end ? firstSpan : SplineBasis.FindSpan(knots, degree, end, SplineKnotSide.Left);
        first = firstSpan - degree;
        return true;
    }

    private static bool TryClassifyRow(ReadOnlySpan<Control> iso, ReadOnlySpan<double> knots, int degree, int first,
        double start, double end, ScaledNumber reach, ScaledNumber stretch, ScaledNumber shrink, out bool collapsed)
    {
        collapsed = false;
        var lower = default(ScaledVector3d);
        var upper = default(ScaledVector3d);
        var largestError = default(ScaledNumber);
        var sign = 0;
        var mixed = false;
        var atInfinity = false;
        foreach (var control in iso)
        {
            if (!TryProjectPoint(control, out var projected))
            {
                // An uncertain weight and a definitely nonzero numerator cannot certify a finite hull.
                if (control.Numerator.Length.MagnitudeWithin(NumeratorLengthError(control)))
                    return false;
                atInfinity = true;
                continue;
            }
            var currentSign = Math.Sign(control.Weight.Significand);
            if (sign == 0)
            {
                lower = upper = projected.Value;
                sign = currentSign;
            }
            else
            {
                lower = new(MinValue(lower.X, projected.Value.X), MinValue(lower.Y, projected.Value.Y),
                    MinValue(lower.Z, projected.Value.Z));
                upper = new(MaxValue(upper.X, projected.Value.X), MaxValue(upper.Y, projected.Value.Y),
                    MaxValue(upper.Z, projected.Value.Z));
                mixed |= sign != currentSign;
            }
            largestError = Max(largestError, projected.Error);
        }

        if (!atInfinity)
        {
            var diameter = upper.Subtract(lower).Length;
            var error = Grow(largestError.Multiply(ScaledNumber.From(2 * Math.Sqrt(3)))
                .Add(Roundoff(diameter, 6)), 8);
            if (diameter.MagnitudeWithin(error) || !mixed && Grow(diameter.Add(error).Multiply(stretch), 4).MagnitudeWithin(reach))
            {
                collapsed = true;
                return true;
            }
            if (!mixed)
                return true;
        }
        if (reach.IsZero)
            return true;

        // Signed weights cannot supply a convex hull. A sampled pair can prove motion,
        // but a small separation cannot prove that the rest of the isocurve is small.
        Span<Partial> samples = stackalloc Partial[3];
        var count = degree + 1;
        Span<Control> polygon = count <= 32 ? stackalloc Control[count] : new Control[count];
        var seen = 0;
        foreach (var t in (ReadOnlySpan<double>)[start, double.Lerp(start, end, .5), end])
        {
            var endSide = t == end && start != end ? SplineKnotSide.Left : SplineKnotSide.Right;
            var begin = SplineBasis.FindSpan(knots, degree, t, endSide) - degree;
            iso.Slice(begin - first, count).CopyTo(polygon);
            if (!TryProjectPoint(Evaluate(polygon, knots, begin, degree, 0, t), out var sample))
                continue;
            foreach (var prior in samples[..seen])
            {
                var threshold = Grow(reach.Divide(shrink).Add(prior.Error).Add(sample.Error)
                    .Add(Roundoff(prior.Value.Length.Add(sample.Value.Length), 8)), 8);
                if (!prior.Value.Subtract(sample.Value).Length.MagnitudeWithin(threshold))
                    return true;
            }
            samples[seen++] = sample;
        }
        return false;
    }

    private static bool TryProjectPoint(Control control, out Partial result)
    {
        result = default;
        if (!TryBoundWeight(control, out var lower))
            return false;
        var point = control.Numerator.Scale(ScaledNumber.From(1).Divide(control.Weight));
        var magnitude = point.Length;
        var error = NumeratorLengthError(control).Add(magnitude.Multiply(control.WeightError))
            .Divide(lower).Add(Roundoff(magnitude, 2));
        result = new(point, Grow(error, 16));
        return true;
    }

    private static bool TryBoundWeight(Control control, out ScaledNumber lower)
    {
        lower = default;
        if (control.Weight.MagnitudeWithin(control.WeightError))
            return false;
        lower = Absolute(control.Weight).Subtract(control.WeightError).Multiply(ScaledNumber.From(1 - Gamma(2)));
        return true;
    }

    private static ScaledNumber NumeratorLengthError(Control control) =>
        Grow(control.NumeratorError.Multiply(ScaledNumber.From(Math.Sqrt(3))), 4);

    private static ScaledNumber MinValue(ScaledNumber a, ScaledNumber b) => a.Subtract(b).Significand < 0 ? a : b;
    private static ScaledNumber MaxValue(ScaledNumber a, ScaledNumber b) => a.Subtract(b).Significand > 0 ? a : b;
}
