// Adapts collapse_near and onto_range in SolidCore's eval/collapse.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal static double BoundaryRoundingMargin(ParameterInterval range) =>
        1e-9 * Math.Max(1, Math.Max(range.Length, range.MaximumMagnitude));

    internal static bool TryClassifyNear(Net source, Point2d point, double reach, out SurfaceSingularDirections directions) =>
        TryClassifyNear(source, point, reach, out directions, out _);

    internal static bool TryClassifyNear(Net source, Point2d point, double reach, out SurfaceSingularDirections directions,
        [NotNullWhen(false)] out EvaluationFailure? failure)
    {
        failure = null;
        directions = SurfaceSingularDirections.None;
        var budget = ScaledNumber.From(reach);
        if (!TryBoundKnotRangeShift(source, point, out var onRange, out var debit, out var moved, out var rationalBeyondBothRanges))
        {
            failure = rationalBeyondBothRanges
                ? new(EvaluationFailureKind.OffRange, FormattableString.Invariant($"({point.X}, {point.Y}) is off the spline's knot range on a rational net, whose continuation past the range is not bounded"))
                : new(EvaluationFailureKind.Unevaluable, "pole classification: the shift onto the spline's knot range is not proved");
            return false;
        }
        if (moved)
        {
            var shift = debit.ToDouble();
            if (!double.IsFinite(shift))
            {
                failure = new(EvaluationFailureKind.Unevaluable, "pole classification: a shift onto the knot range is not finite");
                return false;
            }
            if (budget.MagnitudeWithin(debit))
            {
                failure = new(EvaluationFailureKind.OffRange, FormattableString.Invariant($"OffRangeBeyondReach: ({point.X}, {point.Y}) is off the spline's knot range; moving it onto the range shifts the surface by up to {shift} mm, not under the reach {reach} mm"));
                return false;
            }
            // Spend the full upper bound and round the remaining reach down.
            budget = budget.Subtract(debit).Multiply(ScaledNumber.From(1 - Gamma(2)));
        }
        if (TryClassify(source, onRange, budget, SplineKnotSide.Right, SplineKnotSide.Right, out directions))
            return true;
        failure = new(EvaluationFailureKind.Unevaluable, "pole classification: the isocurve extent is not proved");
        return false;
    }

    internal static bool TryBoundKnotRangeShift(Net source, Point2d point, out Point2d onRange, out ScaledNumber debit,
        out bool moved) => TryBoundKnotRangeShift(source, point, out onRange, out debit, out moved, out _);

    private static bool TryBoundKnotRangeShift(Net source, Point2d point, out Point2d onRange, out ScaledNumber debit,
        out bool moved, out bool rationalBeyondBothRanges)
    {
        debit = default;
        moved = false;
        rationalBeyondBothRanges = false;
        onRange = default;
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
            return false;
        var uRange = new ParameterInterval(source.KnotsU[source.DegreeU], source.EndU);
        var vRange = new ParameterInterval(source.KnotsV[source.DegreeV], source.EndV);
        onRange = new(uRange.Clamp(point.X), vRange.Clamp(point.Y));
        var offU = OutsideRounding(point.X, onRange.X, uRange);
        var offV = OutsideRounding(point.Y, onRange.Y, vRange);
        moved = !offU.IsZero || !offV.IsZero;
        if (!moved)
            return true;

        var spanU = ReadEndSpan(source.KnotsU, source.DegreeU, onRange.X, source.CountU);
        var spanV = ReadEndSpan(source.KnotsV, source.DegreeV, onRange.Y, source.CountV);
        if (!TryBoundAxisShift(source, alongU: true, offU, offV, spanU, spanV.Shortest, out var shiftU) ||
            !TryBoundAxisShift(source, alongU: false, offV, offU, spanV, spanU.Shortest, out var shiftV))
        {
            if (!offU.IsZero && !offV.IsZero)
            {
                rationalBeyondBothRanges = HasVariableEndStripWeights(source, true, spanU) || HasVariableEndStripWeights(source, false, spanV);
                return false;
            }
            return offU.IsZero
                ? TryBoundRationalKnotRangeShift(source, alongU: false, point.Y, onRange.Y, offV, spanV, uRange, out debit)
                : TryBoundRationalKnotRangeShift(source, alongU: true, point.X, onRange.X, offU, spanU, vRange, out debit);
        }
        // Both isocurves can move by the bound, so their diameter can grow by twice that amount.
        debit = Grow(shiftU.Add(shiftV).Multiply(ScaledNumber.From(2)), 64);
        return true;
    }

    private static bool TryBoundRationalKnotRangeShift(Net source, bool alongU, double parameter, double onRange,
        ScaledNumber outside, EndSpan endSpan, ParameterInterval across, out ScaledNumber debit)
    {
        debit = default;
        // The polynomial shortcut already owns common weights. A rational retry only covers one
        // continued axis because the independent transverse parameter is bounded by its active range.
        if (!HasVariableEndStripWeights(source, alongU, endSpan) ||
            !TryBoundRationalPartial(source, alongU, new(Math.Min(parameter, onRange), Math.Max(parameter, onRange)),
                across, ScaledNumber.From(double.MaxValue), out var bound, out var translationError))
            return false;

        // The centered net differs from the original by at most the translation error at each
        // endpoint of the move. A diameter can grow by twice the resulting movement bound.
        var two = ScaledNumber.From(2);
        var movement = outside.Multiply(bound).Add(translationError.Multiply(two));
        debit = Grow(movement.Multiply(two), 64);
        return double.IsFinite(debit.ToDouble());
    }

    private static bool HasVariableEndStripWeights(Net source, bool alongU, EndSpan endSpan)
    {
        var firstWeight = source.Read(0, 0, default).Weight;
        var degree = alongU ? source.DegreeU : source.DegreeV;
        var acrossCount = alongU ? source.CountV : source.CountU;
        for (var i = endSpan.First; i <= endSpan.First + degree; i++)
            for (var j = 0; j < acrossCount; j++)
            {
                var control = alongU ? source.Read(i, j, default) : source.Read(j, i, default);
                if (control.Weight != firstWeight)
                    return true;
            }
        return false;
    }

    private static ScaledNumber OutsideRounding(double value, double boundary, ParameterInterval range) =>
        range.Contains(value, BoundaryRoundingMargin(range)) ? default : Grow(Absolute(Difference(value, boundary)), 4);

    private static EndSpan ReadEndSpan(ReadOnlySpan<double> knots, int degree, double point, int count)
    {
        var span = SplineBasis.FindSpan(knots, degree, point);
        var shortest = double.PositiveInfinity;
        for (var i = degree; i < count; i++)
        {
            var width = knots[i + 1] - knots[i];
            if (width > 0)
                shortest = Math.Min(shortest, width);
        }
        return new(span - degree, Difference(knots[span + 1], knots[span]), ScaledNumber.From(shortest));
    }

    private static bool TryBoundAxisShift(Net source, bool alongU, ScaledNumber outside, ScaledNumber acrossOutside,
        EndSpan span, ScaledNumber shortestAcross, out ScaledNumber shift)
    {
        shift = default;
        var degree = alongU ? source.DegreeU : source.DegreeV;
        if (outside.IsZero || degree == 0)
            return true;
        var knots = alongU ? source.KnotsU : source.KnotsV;
        var transverseDegree = alongU ? source.DegreeV : source.DegreeU;
        var transverseCount = alongU ? source.CountV : source.CountU;
        var firstWeight = source.Read(0, 0, default).Weight;
        if (firstWeight.Significand <= 0 || span.Width.IsZero || shortestAcross.IsZero)
            return false;

        var maxSpeed = default(ScaledNumber);
        for (var i = span.First; i < span.First + degree; i++)
        {
            var knotWidth = Difference(knots[i + degree + 1], knots[i + 1]);
            if (knotWidth.IsZero)
                return false;
            var scale = ScaledNumber.From(degree).Divide(knotWidth);
            for (var j = 0; j < transverseCount; j++)
            {
                var a = alongU ? source.Read(i, j, default) : source.Read(j, i, default);
                var b = alongU ? source.Read(i + 1, j, default) : source.Read(j, i + 1, default);
                if (a.Weight != firstWeight || b.Weight != firstWeight ||
                    !TryProjectPoint(a, out var x) || !TryProjectPoint(b, out var y))
                    return false;
                maxSpeed = Max(maxSpeed, BoundDerivative(x, y, scale));
            }
        }
        var magnitude = ExtensionGrowth(outside, span.Width, degree - 1)
            .Multiply(ExtensionGrowth(acrossOutside, shortestAcross, transverseDegree));
        shift = Grow(outside.Multiply(maxSpeed).Multiply(magnitude), 8);
        return true;
    }

    private static ScaledNumber ExtensionGrowth(ScaledNumber outside, ScaledNumber width, int degree)
    {
        var one = ScaledNumber.From(1);
        if (degree == 0 || outside.IsZero)
            return one;
        // The absolute Bernstein weights sum to (1 + 2 * outside / width)^degree.
        var factor = Grow(one.Add(outside.Multiply(ScaledNumber.From(2)).Divide(width)), 8);
        var product = one;
        for (var i = 0; i < degree; i++)
            product = Grow(product.Multiply(factor), 2);
        return product;
    }

    private static ScaledNumber BoundDerivative(Partial x, Partial y, ScaledNumber scale)
    {
        var distance = x.Value.Subtract(y.Value).Length.Add(x.Error).Add(y.Error)
            .Add(Roundoff(x.Value.Length.Add(y.Value.Length), 8));
        return Grow(distance.Multiply(scale), 12);
    }

    private readonly record struct EndSpan(int First, ScaledNumber Width, ScaledNumber Shortest);
}
