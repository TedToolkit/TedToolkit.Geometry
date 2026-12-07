namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int MaxDeviationSubdivisions = 16;

    private static void ValidateDeviationTolerance(double tolerance)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private bool FitsSurfaceDeviation(BSplineSurface candidate, ScaledNumber budget)
    {
        // The candidate has the same degrees and a subset of the source knot
        // locations. Each rectangle lies in one Bézier span of either surface.
        var u = ReadSpans(_knotsU, DegreeU, new(DomainU.Start, DomainU.End));
        var v = ReadSpans(_knotsV, DegreeV, new(DomainV.Start, DomainV.End));
        foreach (var (rangeU, spanU) in u)
            foreach (var (rangeV, spanV) in v)
            {
                var targetU = SplineBasis.FindSpan(candidate._knotsU, DegreeU, rangeU.Min);
                var targetV = SplineBasis.FindSpan(candidate._knotsV, DegreeV, rangeV.Min);
                var origin = SharedDeviationOrigin(candidate, spanU, spanV, targetU, targetV);
                var rectangle = new Bounds2d(rangeU, rangeV);
                var source = ReadDeviationPatch(rectangle, spanU, spanV, origin);
                var target = candidate.ReadDeviationPatch(rectangle, targetU, targetV, origin);
                if (!FitsPatchDifference(source, target, budget))
                    return false;
            }
        return true;
    }

    private Point3d SharedDeviationOrigin(BSplineSurface candidate, int spanU, int spanV, int targetU, int targetV)
    {
        var first = _controlPoints[(spanU - DegreeU) * _countV + spanV - DegreeV];
        var range = candidate.IncludeDeviationControls(IncludeDeviationControls(new Bounds3d(first), spanU, spanV), targetU, targetV);
        return new(Choose(range.Min.X, range.Max.X), Choose(range.Min.Y, range.Max.Y), Choose(range.Min.Z, range.Max.Z));

        // A shared translation helps with large offsets. Choose one only when
        // each difference is exact by Sterbenz's lemma, or keep the input coordinate.
        static double Choose(double min, double max) =>
            min > 0 && min >= max * .5 ? min : max < 0 && max <= min * .5 ? max : 0;
    }

    private Bounds3d IncludeDeviationControls(Bounds3d bounds, int spanU, int spanV)
    {
        for (var i = spanU - DegreeU; i <= spanU; i++)
            for (var j = spanV - DegreeV; j <= spanV; j++)
                bounds = bounds.Include(_controlPoints[i * _countV + j]);
        return bounds;
    }

    private DeviationControl[] ReadDeviationPatch(Bounds2d rectangle, int spanU, int spanV, Point3d origin)
    {
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var firstU = spanU - DegreeU;
        var firstV = spanV - DegreeV;
        var controls = new DeviationControl[countU * countV];
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
            {
                var index = (firstU + i) * _countV + firstV + j;
                var weight = _weights.Length == 0 ? 1 : _weights[index];
                controls[i * countV + j] = DeviationControl.From(_controlPoints[index], origin, weight);
            }
        controls = ExtractAxis(controls, countU, countV, firstU, _knotsU, rectangle.Min.X, rectangle.Max.X, alongU: true);
        return ExtractAxis(controls, countU, countV, firstV, _knotsV, rectangle.Min.Y, rectangle.Max.Y, alongU: false);
    }

    private bool FitsPatchDifference(DeviationControl[] source, DeviationControl[] target, ScaledNumber budget)
    {
        var sameWeights = true;
        for (var i = 0; i < source.Length; i++)
            sameWeights &= source[i].Weight == target[i].Weight;
        if (sameWeights)
        {
            for (var i = 0; i < source.Length; i++)
                source[i] = source[i].SubtractNumerator(target[i]);
            return FitsDifferenceHull(source, DegreeU, DegreeV, budget, MaxDeviationSubdivisions);
        }

        // For unequal weights use (Np Wq - Nq Wp) / (Wp Wq). The tensor
        // Bernstein product preserves a positive denominator control net.
        var degreeU = checked(2 * DegreeU);
        var degreeV = checked(2 * DegreeV);
        var product = new DeviationControl[checked((degreeU + 1) * (degreeV + 1))];
        var weightsU = new double[DegreeU + 1];
        var weightsV = new double[DegreeV + 1];
        for (var u = 0; u <= degreeU; u++)
        {
            var firstU = SplineControlNet.FillProductWeights(DegreeU, DegreeU, u, weightsU, out var countU);
            for (var v = 0; v <= degreeV; v++)
            {
                var firstV = SplineControlNet.FillProductWeights(DegreeV, DegreeV, v, weightsV, out var countV);
                var value = new DeviationControl();
                for (var i = 0; i < countU; i++)
                    for (var j = 0; j < countV; j++)
                    {
                        var aU = firstU + i;
                        var aV = firstV + j;
                        var a = source[aU * (DegreeV + 1) + aV];
                        var b = target[(u - aU) * (DegreeV + 1) + v - aV];
                        var coefficient = ScaledNumber.From(weightsU[i]).Multiply(ScaledNumber.From(weightsV[j]));
                        value = value.Add(a.DifferenceProduct(b).Scale(coefficient));
                    }
                product[u * (degreeV + 1) + v] = value;
            }
        }
        return FitsDifferenceHull(product, degreeU, degreeV, budget, MaxDeviationSubdivisions);
    }

    private static bool FitsDifferenceHull(DeviationControl[] controls, int degreeU, int degreeV,
        ScaledNumber budget, int subdivisions)
    {
        var upperU = degreeU * (degreeV + 1);
        if (!controls[0].Within(budget) || !controls[degreeV].Within(budget) ||
            !controls[upperU].Within(budget) || !controls[^1].Within(budget))
            return false;
        foreach (var control in controls)
        {
            if (control.Within(budget))
                continue;
            if (subdivisions == 0)
                return false;
            var (first, second) = BisectControlGrid(controls, degreeU, degreeV, alongU: (subdivisions & 1) == 0);
            return FitsDifferenceHull(first, degreeU, degreeV, budget, subdivisions - 1) &&
                FitsDifferenceHull(second, degreeU, degreeV, budget, subdivisions - 1);
        }
        return true;
    }

    private readonly record struct DeviationControl(ScaledNumber X, ScaledNumber Y, ScaledNumber Z, ScaledNumber Weight)
        : ISplineControl<DeviationControl>
    {
        public static DeviationControl From(Point3d point, Point3d origin, double weight)
        {
            var w = ScaledNumber.From(weight);
            return new(ScaledNumber.From(point.X).Subtract(ScaledNumber.From(origin.X)).Multiply(w),
                ScaledNumber.From(point.Y).Subtract(ScaledNumber.From(origin.Y)).Multiply(w),
                ScaledNumber.From(point.Z).Subtract(ScaledNumber.From(origin.Z)).Multiply(w), w);
        }

        public static DeviationControl Blend(DeviationControl left, DeviationControl right, double fraction) =>
            left.Scale(ScaledNumber.From(1 - fraction)).Add(right.Scale(ScaledNumber.From(fraction)));

        public static DeviationControl Blend(DeviationControl left, DeviationControl right, double parameter, double lower, double upper) =>
            parameter == lower ? left : parameter == upper ? right : Blend(left, right, (parameter - lower) / (upper - lower));

        public DeviationControl Add(DeviationControl other) =>
            new(X.Add(other.X), Y.Add(other.Y), Z.Add(other.Z), Weight.Add(other.Weight));

        public DeviationControl Scale(ScaledNumber factor) =>
            new(X.Multiply(factor), Y.Multiply(factor), Z.Multiply(factor), Weight.Multiply(factor));

        public DeviationControl SubtractNumerator(DeviationControl other) =>
            new(X.Subtract(other.X), Y.Subtract(other.Y), Z.Subtract(other.Z), Weight);

        public DeviationControl DifferenceProduct(DeviationControl other) => new(
            X.Multiply(other.Weight).Subtract(other.X.Multiply(Weight)),
            Y.Multiply(other.Weight).Subtract(other.Y.Multiply(Weight)),
            Z.Multiply(other.Weight).Subtract(other.Z.Multiply(Weight)), Weight.Multiply(other.Weight));

        public bool Within(ScaledNumber budget)
        {
            if (!(Weight.Significand > 0))
                return false;
            var squared = X.Multiply(X).Add(Y.Multiply(Y)).Add(Z.Multiply(Z));
            var limit = budget.Multiply(Weight);
            return squared.MagnitudeWithin(limit.Multiply(limit));
        }
    }
}
