// Adapts rational_partial_bound and bezier_piece in SolidCore's eval/collapse.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class CertifiedSplinePartials
{
    private const int RationalBoundLevels = 6;
    private static readonly ScaledNumber MinimumNormal = ScaledNumber.From(Math.ScaleB(1, -1022));

    internal static bool TryBoundRationalPartial(Net source, bool alongU, ParameterInterval along,
        ParameterInterval across, ScaledNumber target, out ScaledNumber bound, out ScaledNumber translationError)
    {
        bound = translationError = default;
        var knots = alongU ? source.KnotsU : source.KnotsV;
        var acrossKnots = alongU ? source.KnotsV : source.KnotsU;
        var degree = alongU ? source.DegreeU : source.DegreeV;
        var acrossDegree = alongU ? source.DegreeV : source.DegreeU;
        var count = alongU ? source.CountU : source.CountV;
        var acrossCount = alongU ? source.CountV : source.CountU;
        if (!(across.Min >= acrossKnots[acrossDegree] && across.Max <= acrossKnots[acrossCount] &&
              across.Min <= across.Max && along.Min < along.Max))
            return false;
        for (var i = 0; i < count - 1; i++)
            if (knots[i + degree + 1] <= knots[i + 1])
                return false; // Motion across a discontinuous knot has no derivative bound.

        var pieces = ReadKnotWindows(knots, degree, count, along);
        var windows = ReadKnotWindows(acrossKnots, acrossDegree, acrossCount, across);
        if (pieces.Count == 0 || windows.Count == 0)
            return false;
        var controls = new Control[count * acrossCount];
        if (!CenterRationalNet(source, alongU, count, acrossCount, controls, out var numeratorError))
            return false;

        var found = false;
        var least = default(ScaledNumber);
        for (var level = 0; level <= RationalBoundLevels; level++)
        {
            if (!TryBoundRationalLevel(knots, degree, acrossDegree, acrossCount, pieces, windows, controls,
                    level, out var current, out var weightFloor))
                return false;
            if (level == 0)
                least = weightFloor;
            if (found && bound.MagnitudeWithin(current))
                break;
            bound = current;
            found = true;
            if (bound.MagnitudeWithin(target))
                break;
        }

        var outside = Max(PositiveDifference(knots[degree], along.Min), PositiveDifference(along.Max, knots[count]));
        var endWidth = ShorterEndSpan(knots, degree, count);
        if (!found || least.IsZero || (!outside.IsZero && endWidth.IsZero))
            return false;
        // The centered numerator's error is bounded with the original positive denominator.
        translationError = Grow(numeratorError.Multiply(ExtensionGrowth(outside, endWidth, degree)).Divide(least), 24);
        return true;
    }

    private static bool CenterRationalNet(Net source, bool alongU, int count, int acrossCount,
        Span<Control> result, out ScaledNumber numeratorError)
    {
        var lower = default(ScaledVector3d);
        var upper = default(ScaledVector3d);
        var hasPoint = false;
        numeratorError = default;
        for (var i = 0; i < count; i++)
            for (var j = 0; j < acrossCount; j++)
            {
                var h = alongU ? source.Read(i, j, default) : source.Read(j, i, default);
                result[i * acrossCount + j] = h;
                if (h.Weight.Significand <= 0 || !TryProjectPoint(h, out var projected))
                    continue;
                var p = projected.Value;
                lower = hasPoint ? new(MinValue(lower.X, p.X), MinValue(lower.Y, p.Y), MinValue(lower.Z, p.Z)) : p;
                upper = hasPoint ? new(MaxValue(upper.X, p.X), MaxValue(upper.Y, p.Y), MaxValue(upper.Z, p.Z)) : p;
                hasPoint = true;
            }
        if (!hasPoint)
            return false;
        var center = lower.Add(upper).Scale(ScaledNumber.From(.5));
        for (var i = 0; i < result.Length; i++)
        {
            var h = result[i];
            var offset = center.Scale(h.Weight);
            var moved = h.Numerator.Subtract(offset);
            var error = NumeratorLengthError(h).Add(Roundoff(offset.Length.Add(moved.Length), 8));
            numeratorError = Max(numeratorError, Grow(error, 8));
            result[i] = new(moved, h.Weight, default, default);
        }
        return true;
    }

    private static bool TryBoundRationalLevel(ReadOnlySpan<double> knots, int degree, int acrossDegree, int stride,
        List<KnotWindow> pieces, List<KnotWindow> windows, ReadOnlySpan<Control> controls, int level,
        out ScaledNumber bound, out ScaledNumber least)
    {
        bound = least = default;
        var cuts = 1 << level;
        var width = degree + 1;
        var height = acrossDegree + 1;
        Span<Control> work = width <= 32 ? stackalloc Control[width] : new Control[width];
        Span<Control> input = width <= 32 ? stackalloc Control[width] : new Control[width];
        var length = checked(width * height);
        Span<RationalControl> grid = length <= 32 ? stackalloc RationalControl[length] : new RationalControl[length];
        foreach (var piece in pieces)
        {
            var begin = piece.Min;
            for (var i = 1; i <= cuts; i++)
            {
                var end = i == cuts ? piece.Max : double.Lerp(piece.Min, piece.Max, i / (double)cuts);
                if (end <= begin)
                    continue;
                foreach (var window in windows)
                {
                    for (var row = 0; row < height; row++)
                    {
                        var j = window.Span - acrossDegree + row;
                        for (var k = 0; k < width; k++)
                            input[k] = controls[(piece.Span - degree + k) * stride + j];
                        for (var k = 0; k < width; k++)
                        {
                            input.CopyTo(work);
                            if (!TryBlossomPiece(knots, piece.Span - degree, work, begin, end, k, out var h) ||
                                h.Weight.Significand <= 0 || !TryProjectPoint(h, out var projected))
                                return false;
                            grid[row * width + k] = new(projected, h.Weight, h.WeightError);
                        }
                    }
                    if (!TryBoundRationalBezier(grid, width, Difference(end, begin), out var step, out var floor))
                        return false;
                    bound = Max(bound, step);
                    least = least.IsZero || floor.MagnitudeWithin(least) ? floor : least;
                }
                begin = end;
            }
        }
        return !least.IsZero;
    }

    private static bool TryBlossomPiece(ReadOnlySpan<double> knots, int first, Span<Control> work,
        double begin, double end, int endCount, out Control value)
    {
        var degree = work.Length - 1;
        value = default;
        for (var level = 1; level <= degree; level++)
        {
            var t = level + endCount <= degree ? begin : end;
            for (var j = degree; j >= level; j--)
            {
                var lo = knots[first + j];
                var hi = knots[first + j + degree + 1 - level];
                var width = Difference(hi, lo);
                if (width.IsZero)
                    return false;
                var a = work[j - 1];
                var b = work[j];
                if (t == lo || t == hi)
                {
                    work[j] = t == lo ? a : b;
                    continue;
                }
                var x = Difference(hi, t).Divide(width);
                var y = Difference(t, lo).Divide(width);
                var ax = Absolute(x);
                var ay = Absolute(y);
                var n = a.Numerator.Scale(x).Add(b.Numerator.Scale(y));
                var w = a.Weight.Multiply(x).Add(b.Weight.Multiply(y));
                var en = a.NumeratorError.Multiply(ax).Add(b.NumeratorError.Multiply(ay))
                    .Add(Roundoff(MaximumComponent(a.Numerator).Multiply(ax).Add(MaximumComponent(b.Numerator).Multiply(ay)), 12));
                var ew = a.WeightError.Multiply(ax).Add(b.WeightError.Multiply(ay))
                    .Add(Roundoff(Absolute(a.Weight).Multiply(ax).Add(Absolute(b.Weight).Multiply(ay)), 12));
                work[j] = new(n, w, Grow(en, 12), Grow(ew, 12));
            }
        }
        value = work[^1];
        return true;
    }

    private static bool TryBoundRationalBezier(ReadOnlySpan<RationalControl> grid, int width, ScaledNumber length,
        out ScaledNumber bound, out ScaledNumber least)
    {
        bound = least = default;
        var high = default(ScaledNumber);
        var lo = grid[0].Point.Value;
        var hi = lo;
        foreach (var control in grid)
        {
            var lower = control.Weight.Subtract(control.WeightError).Multiply(ScaledNumber.From(1 - Gamma(2)));
            least = least.IsZero || lower.MagnitudeWithin(least) ? lower : least;
            high = Max(high, Grow(control.Weight.Add(control.WeightError), 4));
            var p = control.Point.Value;
            lo = new(MinValue(lo.X, p.X), MinValue(lo.Y, p.Y), MinValue(lo.Z, p.Z));
            hi = new(MaxValue(hi.X, p.X), MaxValue(hi.Y, p.Y), MaxValue(hi.Z, p.Z));
        }
        var squaredFloor = least.Multiply(least).Multiply(ScaledNumber.From(1 - Gamma(2)));
        if (!MinimumNormal.MagnitudeWithin(squaredFloor) || !double.IsFinite(high.Multiply(high).ToDouble()))
            return false;
        var center = lo.Add(hi).Scale(ScaledNumber.From(.5));
        var radius = default(ScaledNumber);
        foreach (var c in grid)
            radius = Max(radius, Grow(c.Point.Value.Subtract(center).Length.Add(c.Point.Error), 12));
        for (var k = 0; k < width - 1; k++)
        {
            var step = BoundAcrossDistance(grid, width, k, k + 1, squaredFloor, radius);
            var turn = default(ScaledNumber);
            var far = default(ScaledNumber);
            for (var row = 0; row < grid.Length; row += width)
            {
                var a = grid[row + k];
                var b = grid[row + k + 1];
                turn = Max(turn, Grow(Absolute(a.Weight.Subtract(b.Weight)).Add(a.WeightError).Add(b.WeightError), 8));
            }
            for (var m = 0; m < width; m++)
                far = Max(far, BoundAcrossDistance(grid, width, k, m, squaredFloor, radius));
            bound = Max(bound, Grow(high.Multiply(step).Add(turn.Multiply(far)), 16));
        }
        bound = Grow(bound.Multiply(ScaledNumber.From(width - 1)).Divide(length.Multiply(least)), 32);
        return double.IsFinite(bound.ToDouble()) && (bound.IsZero || MinimumNormal.MagnitudeWithin(bound));
    }

    private static ScaledNumber BoundAcrossDistance(ReadOnlySpan<RationalControl> grid, int width, int a, int b,
        ScaledNumber squaredFloor, ScaledNumber radius)
    {
        if (a == b)
            return default;
        var direct = default(ScaledNumber);
        var cross = default(ScaledNumber);
        for (var j = 0; j < grid.Length; j += width)
        {
            var x = grid[j + a];
            var y = grid[j + b];
            direct = Max(direct, Grow(x.Point.Value.Subtract(y.Point.Value).Length.Add(x.Point.Error).Add(y.Point.Error), 12));
            for (var l = 0; l < grid.Length; l += width)
            {
                var z = grid[l + a];
                var w = grid[l + b];
                var first = x.Weight.Multiply(w.Weight);
                var other = z.Weight.Multiply(y.Weight);
                var error = WeightProductError(x, w).Add(WeightProductError(z, y))
                    .Add(Roundoff(first.Add(other), 6));
                cross = Max(cross, Grow(Absolute(first.Subtract(other)).Add(error), 12));
            }
        }
        return Grow(direct.Add(cross.Divide(squaredFloor).Multiply(radius)), 16);
    }

    private static ScaledNumber WeightProductError(RationalControl a, RationalControl b) =>
        a.WeightError.Multiply(b.Weight.Add(b.WeightError)).Add(a.Weight.Multiply(b.WeightError));

    private static List<KnotWindow> ReadKnotWindows(ReadOnlySpan<double> knots, int degree, int count, ParameterInterval range)
    {
        var first = SplineBasis.FindSpan(knots, degree, knots[degree]);
        var last = SplineBasis.FindSpan(knots, degree, knots[count]);
        var result = new List<KnotWindow>();
        for (var i = first; i <= last; i++)
        {
            if (knots[i] == knots[i + 1])
                continue;
            var min = i == first ? range.Min : Math.Max(range.Min, knots[i]);
            var max = i == last ? range.Max : Math.Min(range.Max, knots[i + 1]);
            if (min <= max)
                result.Add(new(i, min, max));
        }
        return result;
    }

    private static ScaledNumber PositiveDifference(double a, double b) => a >= b ? Grow(Difference(a, b), 4) : default;

    private readonly record struct RationalControl(Partial Point, ScaledNumber Weight, ScaledNumber WeightError);
    private readonly record struct KnotWindow(int Span, double Min, double Max);
}
