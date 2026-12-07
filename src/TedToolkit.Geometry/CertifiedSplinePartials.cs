// Adapts the derivative net and quotient in SolidCore's eval/collapse.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    internal const int Order = 4;
    internal const int Count = (Order + 1) * (Order + 2) / 2;
    internal const int StationOrder = Order + 1;
    internal const int StationCount = (StationOrder + 1) * (StationOrder + 2) / 2;
    private const double UnitRoundoff = 1d / (1L << 53);

    internal static bool TryEvaluate(BSplineSurface surface, Point2d point, SplineKnotSide sideU,
        SplineKnotSide sideV, Span<Partial> partials) =>
        TryEvaluate(new Net(surface), point, sideU, sideV, partials);

    internal static bool TryEvaluate(HomogeneousBSplineSurface surface, Point2d point, SplineKnotSide sideU,
        SplineKnotSide sideV, Span<Partial> partials) =>
        TryEvaluate(new Net(surface), point, sideU, sideV, partials);

    internal static bool TryEvaluate(Net source, Point2d point, SplineKnotSide sideU, SplineKnotSide sideV,
        Span<Partial> partials, int maximumOrder = Order, bool certify = true) =>
        TryEvaluateTensor(source, point, sideU, sideV, partials, maximumOrder, certify, continueEnds: false);

    internal static bool TryEvaluateStation(Net source, Point2d point, Point2d seed, SplineKnotSide? sideU,
        SplineKnotSide? sideV, Span<Partial> partials, int maximumOrder)
    {
        var pinnedU = sideU is { } u ? ReadPinnedSpan(source.KnotsU, source.DegreeU, seed.X, u) : (int?)null;
        var pinnedV = sideV is { } v ? ReadPinnedSpan(source.KnotsV, source.DegreeV, seed.Y, v) : (int?)null;
        return TryEvaluateTensor(source, point, SplineKnotSide.Right, SplineKnotSide.Right, partials,
            maximumOrder, certify: false, continueEnds: true, pinnedU, pinnedV, StationOrder);

        static int ReadPinnedSpan(ReadOnlySpan<double> knots, int degree, double seed, SplineKnotSide side)
        {
            var parameter = Math.Clamp(seed, knots[degree], knots[knots.Length - degree - 1]);
            var span = SplineBasis.FindSpan(knots, degree, parameter);
            var adjacent = side == SplineKnotSide.Left ? knots[span] : knots[span + 1];
            return Math.Abs(seed - adjacent) <= 1e-9 * (1 + Math.Abs(seed))
                ? SplineBasis.FindSpan(knots, degree, adjacent, side) : span;
        }
    }

    private static bool TryEvaluateTensor(Net source, Point2d point, SplineKnotSide sideU, SplineKnotSide sideV,
        Span<Partial> partials, int maximumOrder, bool certify, bool continueEnds, int? pinnedU = null, int? pinnedV = null,
        int layoutOrder = Order)
    {
        var (degreeU, degreeV) = (source.DegreeU, source.DegreeV);
        var knotsU = source.KnotsU;
        var knotsV = source.KnotsV;
        if (!double.IsFinite(point.X) || !double.IsFinite(point.Y))
            return false;
        var u = continueEnds ? Math.Clamp(point.X, knotsU[degreeU], source.EndU) : point.X;
        var v = continueEnds ? Math.Clamp(point.Y, knotsV[degreeV], source.EndV) : point.Y;
        var spanU = pinnedU ?? SplineBasis.FindSpan(knotsU, degreeU, u, sideU);
        var spanV = pinnedV ?? SplineBasis.FindSpan(knotsV, degreeV, v, sideV);
        if (pinnedU is null && !(u >= knotsU[spanU] && u <= knotsU[spanU + 1]) ||
            pinnedV is null && !(v >= knotsV[spanV] && v <= knotsV[spanV + 1]))
            return false;
        var firstU = spanU - degreeU;
        var firstV = spanV - degreeV;
        var countU = degreeU + 1;
        var countV = degreeV + 1;
        var origin = source.GetOrigin(spanU, spanV);
        var length = countU * countV;
        Span<Control> active = length <= 32 ? stackalloc Control[length] : new Control[length];
        Span<Control> column = countU <= 32 ? stackalloc Control[countU] : new Control[countU];
        Span<Control> row = countV <= 32 ? stackalloc Control[countV] : new Control[countV];
        Span<Control> work = countV <= 32 ? stackalloc Control[countV] : new Control[countV];
        Span<Control> net = stackalloc Control[(layoutOrder + 1) * (layoutOrder + 2) / 2];
        net.Clear();
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
                active[i * countV + j] = source.Read(firstU + i, firstV + j, origin);

        // Evaluate the active U derivative net column-wise, then differentiate each reduced V row.
        var lastU = Math.Min(maximumOrder, degreeU);
        for (var i = 0; i <= lastU; i++)
        {
            var activeU = countU - i;
            for (var j = 0; j < countV; j++)
            {
                for (var k = 0; k < activeU; k++)
                    column[k] = active[k * countV + j];
                row[j] = Evaluate(column[..activeU], knotsU, firstU, degreeU, i, point.X);
            }
            var lastV = Math.Min(maximumOrder - i, degreeV);
            for (var j = 0; j <= lastV; j++)
            {
                var activeV = countV - j;
                if (j > 0)
                    Differentiate(row, activeV, 1, knotsV, firstV, degreeV, j);
                row[..activeV].CopyTo(work);
                net[Index(i, j, layoutOrder)] = Evaluate(work[..activeV], knotsV, firstV, degreeV, j, point.Y);
            }
            if (i < lastU)
                Differentiate(active, activeU - 1, countV, knotsU, firstU, degreeU, i + 1);
        }
        if (!Project(net, partials, maximumOrder: maximumOrder, certify: certify, layoutOrder: layoutOrder))
            return false;
        var offset = ScaledVector3d.From(origin.OffsetFrom(default));
        if (!offset.IsZero)
        {
            var zero = partials[0];
            var translated = zero.Value.Add(offset);
            partials[0] = new(translated, zero.Error.Add(Roundoff(translated.Length, 2)));
        }
        return true;
    }

    private static void Differentiate(Span<Control> controls, int count, int stride, ReadOnlySpan<double> knots,
        int first, int degree, int order)
    {
        for (var i = 0; i < count; i++)
        {
            var width = Difference(knots[first + i + degree + 1], knots[first + i + order]);
            var factor = width.IsZero ? default : ScaledNumber.From(count).Divide(width);
            for (var j = 0; j < stride; j++)
            {
                var index = i * stride + j;
                var a = controls[index];
                var b = controls[index + stride];
                var numerator = b.Numerator.Subtract(a.Numerator).Scale(factor);
                var weight = b.Weight.Subtract(a.Weight).Multiply(factor);
                controls[index] = new(numerator, weight,
                    Grow(a.NumeratorError.Add(b.NumeratorError).Multiply(factor), 4)
                        .Add(Roundoff(MaximumComponent(numerator), 4)),
                    Grow(a.WeightError.Add(b.WeightError).Multiply(factor), 4).Add(Roundoff(Absolute(weight), 4)));
            }
        }
    }

    private static Control Evaluate(Span<Control> controls, ReadOnlySpan<double> knots,
        int first, int degree, int order, double parameter)
    {
        var numeratorSize = default(ScaledNumber);
        var weightSize = default(ScaledNumber);
        var numeratorError = default(ScaledNumber);
        var weightError = default(ScaledNumber);
        foreach (var control in controls)
        {
            numeratorSize = Max(numeratorSize, MaximumComponent(control.Numerator));
            weightSize = Max(weightSize, Absolute(control.Weight));
            numeratorError = Max(numeratorError, control.NumeratorError);
            weightError = Max(weightError, control.WeightError);
        }
        for (var level = 1; level < controls.Length; level++)
            for (var i = controls.Length - 1; i >= level; i--)
            {
                var lower = knots[first + i + order];
                var upper = knots[first + i + degree + 1 - level];
                if (parameter == lower)
                    controls[i] = controls[i - 1];
                else if (parameter != upper)
                {
                    var width = Difference(upper, lower);
                    var a = controls[i - 1];
                    var b = controls[i];
                    if (parameter < lower || parameter > upper)
                    {
                        // Continue the polynomial piece in difference form so constant controls
                        // stay constant even when the two blending coefficients become huge.
                        var reverse = parameter > upper;
                        var anchor = reverse ? b : a;
                        var next = reverse ? a : b;
                        var step = reverse ? Difference(upper, parameter).Divide(width) : Difference(parameter, lower).Divide(width);
                        controls[i] = new(anchor.Numerator.Add(next.Numerator.Subtract(anchor.Numerator).Scale(step)),
                            anchor.Weight.Add(next.Weight.Subtract(anchor.Weight).Multiply(step)), default, default);
                    }
                    else
                    {
                        var left = Difference(upper, parameter).Divide(width);
                        var right = Difference(parameter, lower).Divide(width);
                        controls[i] = new(a.Numerator.Scale(left).Add(b.Numerator.Scale(right)),
                            a.Weight.Multiply(left).Add(b.Weight.Multiply(right)), default, default);
                    }
                }
            }
        var operations = 12 * (controls.Length - 1) + 4;
        return controls[^1] with
        {
            NumeratorError = Grow(numeratorError.Add(Roundoff(numeratorSize, operations)), 4),
            WeightError = Grow(weightError.Add(Roundoff(weightSize, operations)), 4),
        };
    }

    private static bool Project(ReadOnlySpan<Control> net, Span<Partial> partials, bool curve = false,
        int maximumOrder = Order, bool certify = true, int layoutOrder = Order)
    {
        var (weight, weightError) = (net[0].Weight, net[0].WeightError);
        var lowerWeight = default(ScaledNumber);
        if (weight.IsZero || certify && !TryBoundWeight(net[0], out lowerWeight))
            return false;
        for (var order = 0; order <= maximumOrder; order++)
            for (var i = curve ? order : 0; i <= order; i++)
            {
                var j = order - i;
                var index = Index(i, j, layoutOrder);
                var h = net[index];
                var numerator = h.Numerator;
                var size = certify ? numerator.Length : default;
                var error = certify ? NumeratorLengthError(h) : default;
                var terms = 0;
                for (var k = 0; k <= i; k++)
                    for (var l = 0; l <= j; l++)
                    {
                        if (k + l == 0)
                            continue;
                        var w = net[Index(k, l, layoutOrder)];
                        var prior = partials[Index(i - k, j - l, layoutOrder)];
                        var coefficient = ScaledNumber.From(Binomial(i, k) * Binomial(j, l));
                        var term = prior.Value.Scale(coefficient.Multiply(w.Weight));
                        numerator = numerator.Subtract(term);
                        if (certify)
                        {
                            size = size.Add(term.Length);
                            error = error.Add(Absolute(w.Weight).Multiply(prior.Error)
                                .Add(w.WeightError.Multiply(prior.Value.Length.Add(prior.Error))).Multiply(coefficient));
                            terms++;
                        }
                    }
                var value = numerator.Scale(ScaledNumber.From(1).Divide(weight));
                if (!certify)
                {
                    partials[index] = new(value, default);
                    continue;
                }
                var magnitude = value.Length;
                error = error.Add(Roundoff(size, 2 * terms + 4)).Add(magnitude.Multiply(weightError))
                    .Divide(lowerWeight).Add(Roundoff(magnitude, 2));
                partials[index] = new(value, Grow(error, 32));
            }
        return true;
    }

    private static int Binomial(int n, int k) => k == 0 || n == k ? 1 : Math.Min(k, n - k) == 2 ? n * (n - 1) / 2 : n;

    internal static int Index(int u, int v, int layoutOrder = Order) => u * (layoutOrder + 1) - u * (u - 1) / 2 + v;

    internal static ScaledNumber Absolute(ScaledNumber value) => new(Math.Abs(value.Significand), value.Exponent);

    internal static ScaledNumber Roundoff(ScaledNumber magnitude, int operations) =>
        magnitude.Multiply(ScaledNumber.From(Gamma(operations)));

    internal static ScaledNumber Grow(ScaledNumber magnitude, int operations) =>
        magnitude.Multiply(ScaledNumber.From(1 + Gamma(operations)));

    private static double Gamma(int operations) => operations * UnitRoundoff / (1 - operations * UnitRoundoff);

    private static ScaledNumber Difference(double a, double b) => ScaledNumber.From(a).Subtract(ScaledNumber.From(b));

    private static ScaledNumber Max(ScaledNumber a, ScaledNumber b) => a.MagnitudeWithin(b) ? b : a;

    private static ScaledNumber MaximumComponent(ScaledVector3d v) =>
        Max(Max(Absolute(v.X), Absolute(v.Y)), Absolute(v.Z));

    internal readonly record struct Partial(ScaledVector3d Value, ScaledNumber Error);

    internal readonly record struct Control(ScaledVector3d Numerator, ScaledNumber Weight,
        ScaledNumber NumeratorError, ScaledNumber WeightError)
    {
        internal static Control FromHomogeneous(HomogeneousPoint3d control) =>
            new(ScaledVector3d.From(control.Numerator), ScaledNumber.From(control.Weight), default, default);

        internal static Control FromCartesian(Point3d point, double weight, Point3d origin = default)
        {
            var scaled = ScaledNumber.From(weight);
            var numerator = ScaledVector3d.From(point.OffsetFrom(origin)).Scale(scaled);
            return new(numerator, scaled, weight == 1 ? default : Roundoff(MaximumComponent(numerator), 1), default);
        }
    }

    internal readonly ref struct Net
    {
        private readonly BSplineSurface? _surface;
        private readonly ReadOnlySpan<HomogeneousPoint3d> _homogeneous;
        private readonly int _countV;

        internal Net(BSplineSurface surface)
        {
            _surface = surface;
            DegreeU = surface.DegreeU;
            DegreeV = surface.DegreeV;
            KnotsU = surface.KnotsU;
            KnotsV = surface.KnotsV;
            _countV = surface.ControlPointCountV;
        }

        internal Net(HomogeneousBSplineSurface surface)
        {
            _homogeneous = surface.ControlPoints;
            DegreeU = surface.DegreeU;
            DegreeV = surface.DegreeV;
            KnotsU = surface.KnotsU;
            KnotsV = surface.KnotsV;
            _countV = KnotsV.Length - DegreeV - 1;
        }

        internal int DegreeU { get; }
        internal int DegreeV { get; }
        internal ReadOnlySpan<double> KnotsU { get; }
        internal ReadOnlySpan<double> KnotsV { get; }
        internal int CountU => KnotsU.Length - DegreeU - 1;
        internal int CountV => _countV;
        internal double EndU => KnotsU[CountU];
        internal double EndV => KnotsV[_countV];

        internal Point3d GetOrigin(int spanU, int spanV) => _surface?.GetDerivativeOrigin(spanU, spanV) ?? default;

        internal bool TryReadCartesian(int u, int v, out Point3d point)
        {
            var index = u * _countV + v;
            if (_surface is null)
                return _homogeneous[index].TryGetCartesianPoint(out point);
            point = _surface.ControlPoints[index];
            return true;
        }

        internal bool HasCommonPositiveWeight()
        {
            if (_surface is null)
            {
                var weight = _homogeneous[0].Weight;
                if (!(weight > 0))
                    return false;
                foreach (var control in _homogeneous[1..])
                    if (control.Weight != weight)
                        return false;
                return true;
            }
            var weights = _surface.Weights;
            return weights.IsEmpty || weights[1..].IndexOfAnyExcept(weights[0]) < 0;
        }

        internal Control Read(int u, int v, Point3d origin)
        {
            var index = u * _countV + v;
            if (_surface is null)
                return Control.FromHomogeneous(_homogeneous[index]);
            var weights = _surface.Weights;
            var weight = weights.IsEmpty ? 1 : weights[index];
            return Control.FromCartesian(_surface.ControlPoints[index], weight, origin);
        }
    }
}
