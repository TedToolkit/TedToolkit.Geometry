// Adapts the strip and hole placement in SolidCore's assembly/wound.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private const double WoundTurn = 4;
    private const double FormAllowance = .5;

    /// <summary>Recovers and places all trim loops on a cylindrical or conical multi-turn form.</summary>
    /// <param name="form">The support created by <see cref="SurfaceSplineForm.CreateWound"/>.</param>
    /// <param name="boundaries">Ordered and directed edge occurrences for each loop.</param>
    /// <param name="curves">The UV splines in input order, each in its spatial curve's parameter direction.</param>
    /// <param name="tolerance">The finite positive model-space tracing tolerance, at most 1000 model units.</param>
    /// <returns>True when the loops close and each hole has exactly one placement on the outer loop's strip.</returns>
    /// <remarks>
    /// Each use can supply an authored curve on the same edge interval. Fitted curves follow the
    /// radial projection of the spatial edge. The longest U extent identifies the outer loop.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The form, boundaries, a loop, or a spatial curve is null.</exception>
    /// <exception cref="ArgumentException">The surface form, an authored interval, or an edge interval is invalid.</exception>
    /// <exception cref="NotSupportedException">An authored UV curve cannot be translated as a spline.</exception>
    public static bool TryRecoverWoundLoops(SurfaceSplineForm form, IReadOnlyList<IReadOnlyList<SurfaceParameterEdgeUse>> boundaries,
        [NotNullWhen(true)] out ICurve2d[][]? curves, double tolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(form);
        ArgumentNullException.ThrowIfNull(boundaries);
        ValidateRecoveryOptions(tolerance, null);
        if (form.ModeledDomain.Width <= WoundTurn)
            throw new ArgumentException("The form must span more than one turn.", nameof(form));
        var axis = WoundAxis.FromLabel(form.Label);
        var count = 0;
        foreach (var boundary in boundaries)
        {
            ArgumentNullException.ThrowIfNull(boundary);
            if (boundary.Count == 0 || boundary.Count > MaximumBoundaryUses - count)
                throw new ArgumentOutOfRangeException(nameof(boundaries), "Each loop must have uses, with at most 100000 in total.");
            count += boundary.Count;
            foreach (var use in boundary)
            {
                ValidateEdgeInterval(use.Edge, evaluateSpatialCurve: use.AuthoredCurve is null);
                if (use.AuthoredCurve is { } authored)
                    ValidateAuthoredCurve(authored, use.Edge.Interval);
            }
        }

        curves = null;
        var result = new ICurve2d[boundaries.Count][];
        var cache = new Dictionary<(ICurve3d Curve, ParameterInterval Range, double Tolerance), BSplineCurve2d>();
        var (low, high) = form.Spline.DomainU;
        var support = new ParameterInterval(low, high);
        var placements = new WoundLoopPlacement[boundaries.Count];
        try
        {
            for (var k = 0; k < boundaries.Count; k++)
            {
                var boundary = boundaries[k];
                var loop = new ICurve2d[boundary.Count];
                for (var i = 0; i < loop.Length; i++)
                {
                    var use = boundary[i];
                    if (use.AuthoredCurve is { } authored)
                    {
                        loop[i] = authored;
                        continue;
                    }
                    var reach = use.EdgeTolerance > tolerance && use.EdgeTolerance <= MaximumTolerance
                        ? use.EdgeTolerance : tolerance;
                    var key = (use.Edge.Curve, use.Edge.Interval, reach);
                    if (!cache.TryGetValue(key, out var traced))
                    {
                        if (!TryTraceWoundEdge(axis, use.Edge, out traced, reach))
                            return false;
                        cache.Add(key, traced);
                    }
                    loop[i] = traced;
                }
                if (!TryPlaceWoundLoop(loop, boundary, support, out placements[k]))
                    return false;
                result[k] = loop;
            }
            if (result.Length > 0 && !PlaceWoundHoles(result, placements, support))
                return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        curves = result;
        return true;
    }

    private static bool TryPlaceWoundLoop(ICurve2d[] loop, IReadOnlyList<SurfaceParameterEdgeUse> boundary,
        ParameterInterval support, out WoundLoopPlacement placement)
    {
        placement = default;
        var moves = new double[loop.Length];
        var first = 0d;
        var previous = 0d;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < loop.Length; i++)
        {
            var curve = loop[i];
            var a = curve.Evaluate(curve.DomainStart);
            var b = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
            if (!IsFinite(a) || !IsFinite(b))
                return false;
            var (start, end) = boundary[i].Edge.IsReversed ? (b.X, a.X) : (a.X, b.X);
            if (i == 0)
                first = start;
            var shift = i == 0 ? 0 : WholePeriodOffset(previous - start, WoundTurn);
            moves[i] = shift;
            previous = end + shift;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            for (var s = 0; s <= 32; s++)
            {
                var u = curve.Evaluate(range.Evaluate(s / 32d)).X + shift;
                low = Math.Min(low, u);
                high = Math.Max(high, u);
            }
        }
        if (!(Math.Abs(previous - first) <= WoundTurn / 2))
            return false;
        var whole = Math.Ceiling((support.Min - FormAllowance - low) / WoundTurn) * WoundTurn;
        if (!double.IsFinite(whole) || !(high + whole <= support.Max + FormAllowance))
            return false;
        placement = new(moves, new(low, high), whole);
        return true;
    }

    private static bool PlaceWoundHoles(ICurve2d[][] loops, WoundLoopPlacement[] placements, ParameterInterval support)
    {
        var outer = 0;
        for (var i = 1; i < loops.Length; i++)
        {
            if (placements[i].Extent.Length > placements[outer].Extent.Length)
                outer = i;
        }
        var outerPlacement = placements[outer];
        var availableTurns = (int)Math.Ceiling((support.Length + 2 * FormAllowance) / WoundTurn);
        for (var i = 0; i < loops.Length; i++)
        {
            if (i == outer)
                continue;
            var place = placements[i];
            var witness = loops[i][0].Evaluate(loops[i][0].DomainStart);
            double? found = null;
            for (var turn = 0; turn <= availableTurns; turn++)
            {
                var shift = place.Whole + turn * WoundTurn;
                if (place.Extent.Max + shift > support.Max + FormAllowance)
                    break;
                var point = Translate(witness, 0, shift);
                if (!InsideWoundLoop(loops[outer], outerPlacement, point))
                    continue;
                if (found.HasValue)
                    return false;
                found = shift;
            }
            if (found is not { } chosen)
                return false;
            placements[i] = place with { Whole = chosen };
        }
        for (var i = 0; i < loops.Length; i++)
        {
            var placement = placements[i];
            for (var j = 0; j < loops[i].Length; j++)
            {
                var by = placement.Moves[j] + placement.Whole;
                if (by != 0)
                    loops[i][j] = Translate(loops[i][j], 0, by);
            }
        }
        return true;
    }

    private static bool InsideWoundLoop(ICurve2d[] loop, WoundLoopPlacement placement, Point2d point)
    {
        var inside = false;
        for (var i = 0; i < loop.Length; i++)
        {
            var curve = loop[i];
            var shift = placement.Moves[i] + placement.Whole;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var previous = range.Min;
            var left = IsLeft(previous);
            for (var cell = 1; cell <= 64; cell++)
            {
                var current = range.Evaluate(cell / 64d);
                var nextLeft = IsLeft(current);
                if (nextLeft != left)
                {
                    var a = previous;
                    var b = current;
                    for (var step = 0; step < 60; step++)
                    {
                        var mid = a + (b - a) / 2;
                        if (mid == a || mid == b)
                            break;
                        if (IsLeft(mid) == left)
                            a = mid;
                        else
                            b = mid;
                    }
                    if (curve.Evaluate(a + (b - a) / 2).Y > point.Y)
                        inside = !inside;
                }
                previous = current;
                left = nextLeft;
            }
            bool IsLeft(double t) => curve.Evaluate(t).X + shift < point.X;
        }
        return inside;
    }

    private readonly record struct WoundLoopPlacement(double[] Moves, ParameterInterval Extent, double Whole);
}
