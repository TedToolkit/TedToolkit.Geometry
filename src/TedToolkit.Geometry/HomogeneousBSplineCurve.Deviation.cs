namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    private const int MaxDeviationSubdivisions = 18;

    internal bool FitsDeviation(HomogeneousBSplineCurve candidate, double tolerance)
    {
        if (DomainStart != candidate.DomainStart || DomainEnd != candidate.DomainEnd)
            return false;

        var budget = ScaledNumber.From(tolerance);
        var source = new ProjectiveControl[Degree + 1];
        var other = new ProjectiveControl[candidate.Degree + 1];
        var a = Degree + 1;
        var b = candidate.Degree + 1;
        var start = DomainStart;
        while (start < DomainEnd)
        {
            while (_knots[a] <= start)
                a++;
            while (candidate._knots[b] <= start)
                b++;
            var end = Math.Min(_knots[a], candidate._knots[b]);
            ReadBezier(start, end, source);
            candidate.ReadBezier(start, end, other);
            if (!FitsBezierDeviation(source, other, budget, MaxDeviationSubdivisions))
                return false;
            start = end;
        }
        return true;
    }

    private static bool FitsBezierDeviation(ProjectiveControl[] source, ProjectiveControl[] other,
        ScaledNumber budget, int remaining)
    {
        if (source.AsSpan().SequenceEqual(other) ||
            (source[0] == other[0] && IsConstant(source) && IsConstant(other)))
            return true;

        // Each shared span also checks the appropriate one-sided projection at its endpoints.
        if (!CompatibleEndpoints(source[0], other[0], budget) || !CompatibleEndpoints(source[^1], other[^1], budget))
            return false;

        var sourceSign = WeightSign(source);
        var otherSign = WeightSign(other);
        if (sourceSign == 0 || otherSign == 0)
            return false;
        if (Math.Abs(sourceSign) == 1 && Math.Abs(otherSign) == 1 && FitsBernsteinProduct(source, other, budget))
            return true;
        if (remaining == 0)
            return false;

        var (firstLeft, firstRight) = SplitBezier(source);
        var (secondLeft, secondRight) = SplitBezier(other);
        return FitsBezierDeviation(firstLeft, secondLeft, budget, remaining - 1) &&
            FitsBezierDeviation(firstRight, secondRight, budget, remaining - 1);
    }

    private static bool IsConstant(ReadOnlySpan<ProjectiveControl> controls)
    {
        foreach (var control in controls[1..])
            if (control != controls[0])
                return false;
        return true;
    }

    // Zero means all weights vanish. Two means that the convex hull still straddles zero.
    private static int WeightSign(ReadOnlySpan<ProjectiveControl> controls)
    {
        var sign = 0;
        foreach (var control in controls)
        {
            var next = Math.Sign(control.Weight.Significand);
            if (next == 0)
                continue;
            if (sign != 0 && sign != next)
                return 2;
            sign = next;
        }
        return sign;
    }

    private static bool CompatibleEndpoints(ProjectiveControl first, ProjectiveControl second, ScaledNumber budget)
    {
        if (first.Weight.IsZero || second.Weight.IsZero)
            return first.Weight.IsZero && second.Weight.IsZero;
        return WithinBudget(DifferenceProduct(first, second), budget);
    }

    private static bool FitsBernsteinProduct(ReadOnlySpan<ProjectiveControl> source, ReadOnlySpan<ProjectiveControl> other,
        ScaledNumber budget)
    {
        if (source.Length == other.Length)
        {
            var equalWeights = true;
            for (var i = 0; i < source.Length; i++)
                equalWeights &= source[i].Weight == other[i].Weight;
            if (equalWeights)
            {
                for (var i = 0; i < source.Length; i++)
                {
                    var difference = source[i].Subtract(other[i]) with { Weight = source[i].Weight };
                    if (!WithinBudget(difference, budget))
                        return false;
                }
                return true;
            }
        }

        // On a sign-certified interval the product denominator has one sign.
        // Bounding every Bernstein control of (A Wb - B Wa) / (Wa Wb) then bounds the whole span.
        var firstDegree = source.Length - 1;
        var secondDegree = other.Length - 1;
        var length = Math.Min(source.Length, other.Length);
        Span<double> blend = length <= 64 ? stackalloc double[length] : new double[length];
        for (var row = 0; row <= firstDegree + secondDegree; row++)
        {
            var first = SplineControlNet.FillProductWeights(firstDegree, secondDegree, row, blend, out var count);
            var control = default(ProjectiveControl);
            for (var i = 0; i < count; i++)
            {
                var a = first + i;
                control = control.Add(DifferenceProduct(source[a], other[row - a]).Scale(ScaledNumber.From(blend[i])));
            }
            if (!WithinBudget(control, budget))
                return false;
        }
        return true;
    }

    private static ProjectiveControl DifferenceProduct(ProjectiveControl first, ProjectiveControl second) => new(
        first.X.Multiply(second.Weight).Subtract(second.X.Multiply(first.Weight)),
        first.Y.Multiply(second.Weight).Subtract(second.Y.Multiply(first.Weight)),
        first.Z.Multiply(second.Weight).Subtract(second.Z.Multiply(first.Weight)),
        first.Weight.Multiply(second.Weight));

    private static bool WithinBudget(ProjectiveControl value, ScaledNumber budget)
    {
        var limit = value.Weight.Multiply(budget);
        return value.SquaredSpatialNorm().MagnitudeWithin(limit.Multiply(limit));
    }

    private static (ProjectiveControl[] Left, ProjectiveControl[] Right) SplitBezier(ProjectiveControl[] source, double fraction = .5) =>
        SplineControlNet.SplitBezier<ProjectiveControl>(source, fraction);
}
