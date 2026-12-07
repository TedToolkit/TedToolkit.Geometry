// Adapts partial_bound in SolidCore's eval/collapse.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal static bool TryBoundPolynomialPartial(Net source, bool alongU, ParameterInterval across,
        ScaledNumber beyond, ScaledNumber beyondAcross, out ScaledNumber bound)
    {
        bound = default;
        if (!source.HasCommonPositiveWeight())
            return false;
        var knots = alongU ? source.KnotsU : source.KnotsV;
        var transverseKnots = alongU ? source.KnotsV : source.KnotsU;
        var degree = alongU ? source.DegreeU : source.DegreeV;
        var transverseDegree = alongU ? source.DegreeV : source.DegreeU;
        var count = alongU ? source.CountU : source.CountV;
        var transverseCount = alongU ? source.CountV : source.CountU;
        var range = new ParameterInterval(transverseKnots[transverseDegree], transverseKnots[transverseCount]);
        var margin = BoundaryRoundingMargin(range);
        if (!range.Contains(across.Min, margin) || !range.Contains(across.Max, margin))
            return false;
        var strip = new ParameterInterval(range.Clamp(across.Min), range.Clamp(across.Max));
        if (!TryReadRange(transverseKnots, transverseDegree, strip, out var start, out var end, out var first, out var last))
            return false;
        if (degree == 0 && count > 1)
            return false;
        var endWidth = ShorterEndSpan(knots, degree, count);
        var transverseWidth = ShorterEndSpan(transverseKnots, transverseDegree, transverseCount);
        if ((degree > 1 && !beyond.IsZero && endWidth.IsZero) ||
            (transverseDegree > 0 && !beyondAcross.IsZero && transverseWidth.IsZero))
            return false;

        var fixedParameter = start == end && beyondAcross.IsZero;
        var width = transverseDegree + 1;
        Span<Control> work = fixedParameter
            ? (width <= 32 ? stackalloc Control[width] : new Control[width])
            : [];
        Span<Partial> line = count <= 32 ? stackalloc Partial[count] : new Partial[count];
        for (var j = first; j <= (fixedParameter ? first : last); j++)
        {
            for (var i = 0; i < count; i++)
            {
                if (!fixedParameter)
                {
                    if (!TryReadPolynomialPoint(source, alongU, i, j, out line[i]))
                        return false;
                    continue;
                }
                for (var l = 0; l < width; l++)
                {
                    if (!TryReadPolynomialPoint(source, alongU, i, j + l, out var point))
                        return false;
                    work[l] = new(point.Value, ScaledNumber.From(1), point.Error, default);
                }
                if (!TryProjectPoint(Evaluate(work, transverseKnots, j, transverseDegree, 0, start), out line[i]))
                    return false;
            }
            for (var i = 0; i < count - 1; i++)
            {
                var step = Difference(knots[i + degree + 1], knots[i + 1]);
                if (step.IsZero)
                    return false;
                bound = Max(bound, BoundDerivative(line[i], line[i + 1], ScaledNumber.From(degree).Divide(step)));
            }
        }
        bound = Grow(bound.Multiply(ExtensionGrowth(beyond, endWidth, Math.Max(0, degree - 1)))
            .Multiply(ExtensionGrowth(beyondAcross, transverseWidth, transverseDegree)), 24);
        return true;
    }

    private static bool TryReadPolynomialPoint(Net source, bool alongU, int i, int j, out Partial point) =>
        TryProjectPoint(alongU ? source.Read(i, j, default) : source.Read(j, i, default), out point) &&
        point.Value.ToVector().IsFinite;

    private static ScaledNumber ShorterEndSpan(ReadOnlySpan<double> knots, int degree, int count)
    {
        var a = Difference(knots[degree + 1], knots[degree]);
        var b = Difference(knots[count], knots[count - 1]);
        return a.MagnitudeWithin(b) ? a : b;
    }

    internal static double ToUpperDouble(ScaledNumber bound)
    {
        var value = bound.ToDouble();
        if (!double.IsFinite(value))
            return value;
        var represented = ScaledNumber.From(value);
        return represented != bound && represented.MagnitudeWithin(bound) ? double.BitIncrement(value) : value;
    }
}
