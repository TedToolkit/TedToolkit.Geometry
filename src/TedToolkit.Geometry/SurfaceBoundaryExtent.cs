// Adapts extent in SolidCore's eval/form.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A spatial boundary curve, its active parameter interval and the loop's traversal direction.</summary>
public readonly record struct SurfaceBoundaryEdge(ICurve3d Curve, ParameterInterval Interval, bool IsReversed = false);

/// <summary>Measures a surface's parameter range directly from its spatial boundaries.</summary>
public static partial class SurfaceBoundaryExtent
{
    private const int MinimumSamples = 32;
    private const int MaximumSamples = 1 << 14;

    /// <summary>Projects directed boundary loops into the surface's chart and measures their unwrapped rectangle.</summary>
    /// <param name="surface">An analytic surface, spline surface, or placed revolution.</param>
    /// <param name="loops">The directed spatial boundaries, with the face on the left in its natural chart.</param>
    /// <param name="tolerance">The finite nonnegative model-space reach for free pole parameters and turn rounding.</param>
    /// <param name="extent">The measured rectangle or the initial extent on failure.</param>
    /// <returns>Whether the boundary could be measured with positive width in both directions.</returns>
    /// <remarks>The boundaries are projected even where they deviate from the support. Planar spline bounds include
    /// their coordinate extrema. Other extrema are refined within brackets found on the sampled edges.</remarks>
    /// <exception cref="ArgumentException">A loop or boundary edge is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface supplies no supported projection domain.</exception>
    /// <exception cref="ArithmeticException">A pole classification is indeterminate, or a winding edge passes through a cone apex.</exception>
    public static bool TryMeasure(ISurface3d surface, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out Bounds2d extent)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return TryMeasure(ExtentChart.FromSurface(surface), loops, tolerance, out extent);
    }

    internal static bool TryMeasure(IBrepFaceLabel label, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out Bounds2d extent, bool useFaceSide = false)
    {
        ArgumentNullException.ThrowIfNull(label);
        return TryMeasure(ExtentChart.FromLabel(label), loops, tolerance, out extent, useFaceSide);
    }

    private static bool TryMeasure(ExtentChart chart, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out Bounds2d extent, bool useFaceSide = false)
    {
        extent = default;
        if (!TryReadBoundaryRanges(chart, loops, tolerance, out var combined, out var backtracking, out _, out _, useFaceSide: useFaceSide) ||
            !combined[0].HasValues || !combined[1].HasValues)
            return false;
        var u = LimitTurns(combined[0], chart.Period(0), chart.CanWind, backtracking,
            chart.AngularReach(new(combined[1].Min, combined[1].Max), tolerance));
        var v = LimitTurns(combined[1], chart.Period(1), canWind: false, 0, 0);
        if (!(u.Max > u.Min && v.Max > v.Min && double.IsFinite(u.Max - u.Min) && double.IsFinite(v.Max - v.Min)))
            return false;
        extent = new(u.Min, v.Min, u.Max, v.Max);
        return true;
    }

    internal static bool TryReadPeriodicCoverage(ISurface3d surface, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out ParameterInterval? u, out ParameterInterval? v)
    {
        u = v = null;
        if (loops.Count == 0)
            return true;

        var chart = ExtentChart.FromSurface(surface);
        if (!TryReadBoundaryRanges(chart, loops, tolerance, out var ranges, out _, out var winds, out var winding, surface) ||
            !ranges[0].HasValues || !ranges[1].HasValues || Math.Abs(winding.X) > 1 || Math.Abs(winding.Y) > 1)
            return false;

        u = ReadCoverage(ranges[0], chart.Period(0), winds.U || winding.Y != 0);
        v = ReadCoverage(ranges[1], chart.Period(1), winds.V || winding.X != 0);
        return true;

        static ParameterInterval? ReadCoverage(Range range, double period, bool full) =>
            period <= 0 || full || range.Max - range.Min >= period * (1 - ConicSplineForm.TurnSlack)
                ? null : new(range.Min, range.Max);
    }

    private static bool TryReadBoundaryRanges(ExtentChart chart, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out Bounds2dAccumulator combined, out double backtracking, out (bool U, bool V) winds,
        out Vector2d winding, ISurface3d? boundarySupport = null, bool useFaceSide = false)
    {
        ArgumentNullException.ThrowIfNull(loops);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        combined = new();
        backtracking = 0;
        winds = default;
        winding = default;
        foreach (var boundary in loops)
        {
            ArgumentNullException.ThrowIfNull(boundary);
            if (!new LoopExtent(chart, tolerance, boundarySupport, useFaceSide).TryMeasure(boundary, out var loop, out var back, out var turns))
                return false;
            backtracking = Math.Max(backtracking, back);
            winds = (winds.U || turns.X != 0, winds.V || turns.Y != 0);
            winding = new(winding.X + turns.X, winding.Y + turns.Y);
            for (var axis = 0; axis < 2; axis++)
            {
                var range = loop[axis];
                if (!range.HasValues)
                    continue;
                var offset = BestOffset(combined[axis], range, chart.Period(axis));
                combined.Include(axis, range.Min + offset);
                combined.Include(axis, range.Max + offset);
            }
        }
        return true;
    }

    private static Range LimitTurns(Range range, double period, bool canWind, double backtracking, double reach)
    {
        if (!(period > 0))
            return range;
        var width = range.Max - range.Min;
        if (width <= ConicSplineForm.TurnSlack * period)
            return new(range.Min, range.Min + period);
        var room = period * ConicSplineForm.TurnSlack + 2 * reach;
        return canWind && width > period + room && backtracking > period + room
            ? range : new(range.Min, Math.Min(range.Max, range.Min + period));
    }

    private static double BestOffset(Range existing, Range loop, double period)
    {
        if (!(period > 0 && existing.HasValues))
            return 0;
        var best = WholePeriods(((existing.Min / 2 + existing.Max / 2) - (loop.Min / 2 + loop.Max / 2)) / period) * period;
        var width = Span(best);
        foreach (var shift in new[] { best - period, best + period })
        {
            var span = Span(shift);
            if (span < width)
                (best, width) = (shift, span);
        }
        return best;

        double Span(double shift) => Math.Max(existing.Max, loop.Max + shift) - Math.Min(existing.Min, loop.Min + shift);
    }

    private static double WholePeriods(double turns) => Math.Round(turns, MidpointRounding.AwayFromZero);

    private static double Coordinate(Point2d point, int axis) => axis == 0 ? point.X : point.Y;

    private sealed class LoopExtent(ExtentChart chart, double tolerance, ISurface3d? boundarySupport, bool useFaceSide)
    {
        private readonly List<Bound> _bounds = [];
        private readonly List<Point2d> _shifts = [default];
        private Point2d? _first;
        private Point2d? _last;
        private Point2d _polePoint;
        private SurfaceSingularDirections _pole;
        private SurfaceSingularDirections _passedDirections;
        private bool _startsAtPole;
        private bool _hasHalfTurnPoleCrossing;

        public bool TryMeasure(IReadOnlyList<SurfaceBoundaryEdge> edges, out Bounds2dAccumulator bounds, out double backtracking,
            out Vector2d winding)
        {
            bounds = new();
            backtracking = 0;
            winding = default;
            foreach (var edge in edges)
            {
                if (edge.Curve is null || !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
                    throw new ArgumentException("A boundary edge requires a curve and a finite positive interval.", nameof(edges));
                if (!TraceEdge(edge))
                    return false;
            }

            var crossings = _shifts.Count - 1;
            // A near-half-turn crossing leaves two possible branches. Like a seam, the loop uses
            // the face side to choose its branch when its pole turns cannot be fixed by closure.
            var followFaceSide = crossings + (_startsAtPole || _pole != SurfaceSingularDirections.None ? 1 : 0) >= 2
                && (useFaceSide || _hasHalfTurnPoleCrossing || IsSeamLoop(edges));
            for (var axis = 0; axis < 2; axis++)
            {
                var period = chart.Period(axis);
                var poleFlag = Direction(axis);
                if (period > 0 && (_passedDirections & poleFlag) != 0)
                {
                    var raw = new Range(double.PositiveInfinity, double.NegativeInfinity);
                    foreach (var value in _bounds)
                        if (value.Axis == axis)
                            raw = raw.Include(value.Value);
                    if (raw.HasValues && raw.Max - raw.Min <= ConicSplineForm.TurnSlack * period)
                    {
                        bounds.Include(axis, raw.Min);
                        bounds.Include(axis, raw.Min + period);
                        continue;
                    }
                }
                var net = _first is { } first && _last is { } last ? Coordinate(last, axis) - Coordinate(first, axis) : 0;
                var turns = period > 0 && (_passedDirections & poleFlag) == 0 ? WholePeriods(net / period) : 0;
                winding = axis == 0 ? new(turns, winding.Y) : new(winding.X, turns);
                var closure = period > 0 && crossings > 0 ? -WholePeriods(net / period) * period : 0;
                foreach (var value in _bounds)
                {
                    if (value.Axis != axis)
                        continue;
                    var shift = followFaceSide ? Coordinate(_shifts[value.Crossings], axis) : value.Crossings > 0 ? closure : 0;
                    bounds.Include(axis, value.Value + shift);
                }
                if (axis == 0 && bounds[0].HasValues)
                    backtracking = Math.Max(0, bounds[0].Max - bounds[0].Min - Math.Min(Math.Abs(net + closure), period));
            }
            return true;
        }

        private bool TraceEdge(SurfaceBoundaryEdge edge)
        {
            // On an affine chart a spline projects exactly. Include span extrema so a short lobe between
            // sample stations cannot be clipped by the planar face's modeled domain.
            if (chart.TryReadPlanarSplineBounds(edge, out var bounds))
            {
                _bounds.Add(new(0, 0, bounds.Min.X));
                _bounds.Add(new(0, 0, bounds.Max.X));
                _bounds.Add(new(0, 1, bounds.Min.Y));
                _bounds.Add(new(0, 1, bounds.Max.Y));
                return true;
            }
            var angularStations = boundarySupport is not null ? chart.ReadAngularStations(edge) : null;
            var count = angularStations is null && chart.CanWind ? ReadSampleCount(edge) : MinimumSamples;
            if (count > MaximumSamples)
                return false;
            var start = edge.IsReversed ? edge.Interval.Max : edge.Interval.Min;
            var end = edge.IsReversed ? edge.Interval.Min : edge.Interval.Max;
            var stations = angularStations ?? [];
            if (stations.Length > 0)
            {
                var combined = new SortedSet<double>(stations);
                for (var i = 0; i <= count; i++)
                    combined.Add(RegularStation(i));
                stations = combined.ToArray();
                if (edge.IsReversed)
                    Array.Reverse(stations);
            }
            var samples = new Sample[stations.Length == 0 ? count + 1 : stations.Length];
            for (var i = 0; i < samples.Length; i++)
            {
                var t = stations.Length == 0 ? RegularStation(i) : stations[i];
                var side = (i == samples.Length - 1) == edge.IsReversed ? SplineKnotSide.Right : SplineKnotSide.Left;
                var hint = _pole == SurfaceSingularDirections.None ? _last : null;
                if (!Project(edge, t, side, hint, out var uv))
                    return false;
                if (_pole != SurfaceSingularDirections.None && _last is { } before)
                    uv = chart.Unwrap(uv, before);
                var pole = chart.PoleAt(uv, tolerance);
                if (pole != SurfaceSingularDirections.None)
                {
                    _startsAtPole |= !_first.HasValue;
                    _pole = pole;
                    _polePoint = uv;
                    _passedDirections |= pole;
                }
                else
                {
                    if (_last is { } previous && _pole != SurfaceSingularDirections.None)
                    {
                        _hasHalfTurnPoleCrossing |= IsHalfTurnAcrossPole(previous, uv);
                        var lastShift = _shifts[^1];
                        _shifts.Add(new(lastShift.X + PoleJump(previous, uv, 0), lastShift.Y + PoleJump(previous, uv, 1)));
                    }
                    _pole = SurfaceSingularDirections.None;
                    _first ??= uv;
                    _last = uv;
                }
                var crossings = _shifts.Count - 1;
                for (var axis = 0; axis < 2; axis++)
                    if ((pole & Direction(axis)) == 0)
                        _bounds.Add(new(crossings, axis, Coordinate(uv, axis)));
                samples[i] = new(t, uv, pole, crossings);
            }
            RefineExtremes(edge, samples);
            return true;

            double RegularStation(int index)
            {
                var fraction = (double)index / count;
                return start * (1 - fraction) + end * fraction;
            }
        }

        private int ReadSampleCount(SurfaceBoundaryEdge edge)
        {
            var maximumTurns = 0d;
            var atApex = false;
            for (var i = 0; i <= MinimumSamples; i++)
            {
                var t = i == MinimumSamples ? edge.Interval.Max : edge.Interval.Min + edge.Interval.Length * i / MinimumSamples;
                if (!chart.TryReadTurnRate(edge, t, tolerance, out var turns, out var pole))
                    return MaximumSamples + 1;
                maximumTurns = Math.Max(maximumTurns, turns);
                atApex |= pole;
            }
            if (atApex && maximumTurns > 1)
                throw new ArithmeticException("A winding cone boundary passes through its apex.");
            var needed = Math.Ceiling(8 * maximumTurns);
            return needed > MaximumSamples ? MaximumSamples + 1 : Math.Max(MinimumSamples, (int)needed);
        }

        private void RefineExtremes(SurfaceBoundaryEdge edge, ReadOnlySpan<Sample> samples)
        {
            for (var i = 0; i < samples.Length; i++)
            {
                var sample = samples[i];
                var before = samples[Math.Max(0, i - 1)];
                var after = samples[Math.Min(samples.Length - 1, i + 1)];
                var nearbyPoles = before.Pole | sample.Pole | after.Pole;
                for (var axis = 0; axis < 2; axis++)
                {
                    if ((nearbyPoles & Direction(axis)) != 0)
                        continue;
                    var (a, q, b) = (Coordinate(before.Uv, axis), Coordinate(sample.Uv, axis), Coordinate(after.Uv, axis));
                    if (q >= Math.Max(a, b) && q > Math.Min(a, b))
                        AddExtreme(edge, before.T, after.T, sample, axis, 1);
                    else if (q <= Math.Min(a, b) && q < Math.Max(a, b))
                        AddExtreme(edge, before.T, after.T, sample, axis, -1);
                }
            }
        }

        private void AddExtreme(SurfaceBoundaryEdge edge, double before, double after, Sample seed, int axis, double sign)
        {
            var maximum = GoldenMaximum(Math.Min(before, after), Math.Max(before, after), At);
            if (double.IsFinite(maximum))
                _bounds.Add(new(seed.Crossings, axis, sign * maximum));

            double At(double t) => Project(edge, t, t == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right, seed.Uv, out var uv)
                ? sign * Coordinate(uv, axis) : double.NegativeInfinity;
        }

        private bool Project(SurfaceBoundaryEdge edge, double t, SplineKnotSide side, Point2d? near, out Point2d result)
        {
            result = default;
            try
            {
                var point = edge.Curve.Evaluate(t, side);
                if (!chart.TryProject(point, near, out result))
                    return false;
                if (boundarySupport is null)
                    return true;
                var lift = boundarySupport.Evaluate(result.X, result.Y);
                var roundoff = 64 * (double.BitIncrement(1d) - 1) * Math.Max(1, Math.Max(point.MaximumMagnitude, lift.MaximumMagnitude));
                return lift.OffsetFrom(point).Length <= tolerance + roundoff;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return false;
            }
        }

        private double PoleJump(Point2d before, Point2d after, int axis)
        {
            var period = chart.Period(axis);
            if ((_pole & Direction(axis)) == 0 || !(period > 0))
                return 0;
            var top = Coordinate(_polePoint, 1 - axis) > Coordinate(before, 1 - axis);
            var sign = (axis == 0) == top ? -1 : 1;
            var gap = sign * (Coordinate(after, axis) - Coordinate(before, axis));
            var least = ConicSplineForm.TurnSlack * period;
            var turns = gap > least ? 1 - Math.Ceiling((gap - least) / period) : 1 + Math.Floor((least - gap) / period);
            return sign * turns * period;
        }

        // SolidCore eval/form.rs::half_turn uses the chord to the pole at the nearer station.
        private bool IsHalfTurnAcrossPole(Point2d before, Point2d after)
        {
            if (!chart.TryEvaluatePoint(before, out var beforePoint) || !chart.TryEvaluatePoint(after, out var afterPoint)
                || !chart.TryEvaluatePoint(_polePoint, out var polePoint))
                return false;

            var near = Math.Min(Math.Sqrt(beforePoint.OffsetFrom(polePoint).LengthSquared),
                Math.Sqrt(afterPoint.OffsetFrom(polePoint).LengthSquared));
            if (!(near > 0))
                return false;

            var angle = 2 * Math.Asin(Math.Min(Math.Max(tolerance, 0) / near, 1));
            for (var axis = 0; axis < 2; axis++)
            {
                var period = chart.Period(axis);
                if ((_pole & Direction(axis)) == 0 || !(period > 0 && double.IsFinite(period)))
                    continue;
                var gap = PeriodicParameterMath.PositiveRemainder(Coordinate(after, axis) - Coordinate(before, axis), period);
                if (Math.Abs(gap - .5 * period) <= period * ConicSplineForm.TurnSlack + angle)
                    return true;
            }
            return false;
        }

        private static bool IsSeamLoop(IReadOnlyList<SurfaceBoundaryEdge> edges)
        {
            var used = new HashSet<SurfaceBoundaryEdge>();
            foreach (var edge in edges)
            {
                if (used.Contains(edge with { IsReversed = !edge.IsReversed }))
                    return true;
                used.Add(edge);
            }
            return false;
        }
    }

    private static SurfaceSingularDirections Direction(int axis) => axis == 0 ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;

    private static double GoldenMaximum(double a, double b, Func<double, double> evaluate)
    {
        const double ratio = .6180339887498948;
        var best = Math.Max(evaluate(a), evaluate(b));
        var c = b - ratio * (b - a);
        var d = a + ratio * (b - a);
        var fc = evaluate(c);
        var fd = evaluate(d);
        while (b - a > 1e-15 * (1 + Math.Max(Math.Abs(a), Math.Abs(b))))
        {
            if (fc >= fd)
            {
                (b, d, fd) = (d, c, fc);
                c = b - ratio * (b - a);
                fc = evaluate(c);
            }
            else
            {
                (a, c, fc) = (c, d, fd);
                d = a + ratio * (b - a);
                fd = evaluate(d);
            }
        }
        return Math.Max(best, Math.Max(fc, fd));
    }

    private readonly record struct Range(double Min, double Max)
    {
        public bool HasValues => Min <= Max;
        public Range Include(double value) => new(Math.Min(Min, value), Math.Max(Max, value));
    }

    private sealed class Bounds2dAccumulator
    {
        private readonly Range[] _axes = [new(double.PositiveInfinity, double.NegativeInfinity), new(double.PositiveInfinity, double.NegativeInfinity)];

        public Range this[int index] => _axes[index];

        public void Include(int axis, double value) => _axes[axis] = _axes[axis].Include(value);
    }

    private readonly record struct Sample(double T, Point2d Uv, SurfaceSingularDirections Pole, int Crossings);
    private readonly record struct Bound(int Crossings, int Axis, double Value);
}
