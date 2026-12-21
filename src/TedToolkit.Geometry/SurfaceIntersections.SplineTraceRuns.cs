// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts seam, pole, knot and corner handling from solidcore-ssi/src/curves.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Splits a traced spline intersection and fits its spatial and parameter curves.</summary>
    /// <param name="first">The first prepared spline chart.</param>
    /// <param name="second">The second prepared spline chart.</param>
    /// <param name="samples">Ordered witnesses in the original coordinates of the two charts.</param>
    /// <param name="tolerance">The positive finite sampled distance allowed between the curves.</param>
    /// <param name="pieces">The fitted pieces in trace order. A closed trace may start at a split.</param>
    /// <param name="isClosed">Whether the last witness connects to the first. The closing witness may be omitted.</param>
    /// <param name="cancellationToken">Cancels splitting and fitting.</param>
    /// <returns>True if all positive-length pieces fit within tolerance at the sampled positions.</returns>
    /// <remarks>
    /// Each piece stays in both charts. At a seam the two endpoints represent the same spatial point
    /// with different parameters. At a pole each piece uses the parameters of its own approach.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A prepared chart is null.</exception>
    /// <exception cref="ArgumentException">A witness is nonfinite or outside its chart.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryFitSplineTracePieces(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        ReadOnlySpan<SurfaceIntersectionSample> samples, double tolerance, out FittedSplineIntersectionTrace[] pieces,
        bool isClosed = false, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        pieces = [];
        var splitter = new SplineTraceRuns(first, second, tolerance, cancellationToken);
        var runs = splitter.Split(samples, isClosed);
        if (runs.Count == 0)
            return false;
        var result = new FittedSplineIntersectionTrace[runs.Count];
        for (var i = 0; i < runs.Count; i++)
        {
            var run = runs[i];
            var periodic = isClosed && runs.Count == 1 && run[0] == run[^1] &&
                !splitter.IsPole(run[0]) && !SplineTraceRuns.IsCorner(run[^2], run[0], run[1]);
            var fitter = new SplineTraceFitter(first.Surface, second.Surface, tolerance, periodic, cancellationToken, splitter);
            if (!fitter.TryFit(run, out var fit))
                return false;
            result[i] = fit;
        }
        pieces = result;
        return true;
    }

    private sealed class SplineTraceRuns(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        double tolerance, CancellationToken cancellationToken)
    {
        private const double BoundaryFraction = 1e-9;
        private static readonly double CornerCosine = Math.Cos(.5);
        private readonly PreparedSplineIntersectionPatch[] _charts = [first, second];
        private readonly TraceAxis[] _axes = [ReadAxis(first, 0), ReadAxis(first, 1), ReadAxis(second, 2), ReadAxis(second, 3)];

        internal List<List<SurfaceIntersectionSample>> Split(ReadOnlySpan<SurfaceIntersectionSample> samples, bool closed)
        {
            foreach (var sample in samples)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ValidateSplineTraceSample(first.Surface, second.Surface, sample);
            }
            var output = new List<List<SurfaceIntersectionSample>>();
            if (samples.Length < (closed ? 3 : 2))
                return output;

            var start = closed ? samples[0] : SnapPole(samples[0]);
            var run = new List<SurfaceIntersectionSample> { start };
            var previous = start;
            for (var i = 1; i < samples.Length + (closed ? 1 : 0); i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var node = i == samples.Length ? start : samples[i];
                if (!closed && i + 1 == samples.Length)
                    node = SnapPole(node);
                if (TryFindPole(previous, node, out var end, out var restart))
                {
                    CrossSeam(previous, end);
                    run.Add(end);
                    Finish();
                    run.Add(restart);
                    CrossSeam(restart, node);
                }
                else
                {
                    var from = CopyPoleApproach(previous, node);
                    var to = CopyPoleApproach(node, previous);
                    CrossSeam(from, to);
                }

                run.Add(node);
                if (IsPole(node))
                {
                    Finish();
                    run.Add(node);
                }
                previous = node;
            }
            output.Add(run);
            if (closed && output.Count > 1 && !IsPole(start))
            {
                var last = output[^1];
                output.RemoveAt(output.Count - 1);
                // Preserve both seam copies when the chosen first sample already lies at the split.
                if (last[^1] == output[0][0])
                {
                    last.AddRange(output[0].Skip(1));
                    output[0] = last;
                }
                else
                {
                    output.Add(last);
                }
            }

            var pieces = new List<List<SurfaceIntersectionSample>>();
            foreach (var piece in output)
            {
                if (piece.Count < 2)
                    continue;
                PlacePoleEnds(piece);
                SplitAtCorners(InsertKnots(piece), pieces);
            }
            return pieces;

            void Finish()
            {
                output.Add(run);
                run = [];
            }

            void CrossSeam(SurfaceIntersectionSample a, SurfaceIntersectionSample b)
            {
                var near = Unwrap(b, a);
                foreach (var axis in _axes)
                {
                    var x = GetCoordinate(a, axis.Index);
                    var y = GetCoordinate(near, axis.Index);
                    if (y == GetCoordinate(b, axis.Index))
                        continue;
                    if (axis.IsAtBoundary(y))
                    {
                        run.Add(Bound(near));
                        Finish();
                        return;
                    }
                    if (axis.IsAtBoundary(x))
                    {
                        Finish();
                        run.Add(Bound(Shift(a, near, b)));
                        return;
                    }
                    var edge = y > axis.Range.Max ? axis.Range.Max : axis.Range.Min;
                    var fraction = Math.Clamp((edge - x) / (y - x), 0, 1);
                    var guess = SetCoordinate(Interpolate(a, near, fraction), axis.Index, edge);
                    if (!TrySettle(guess, axis.Index, out var seam) || !StaysOnStep(a, b, seam.Point, 1.5))
                        seam = guess;
                    run.Add(Bound(seam));
                    Finish();
                    run.Add(Bound(Shift(seam, near, b)));
                    return;
                }
            }
        }

        internal bool IsPole(SurfaceIntersectionSample node)
        {
            foreach (var axis in _axes)
                if (axis.IsAtPole(GetCoordinate(node, axis.Index)))
                    return true;
            return false;
        }

        private SurfaceIntersectionSample CopyPoleApproach(SurfaceIntersectionSample node, SurfaceIntersectionSample neighbor)
        {
            foreach (var axis in _axes)
                if (axis.IsAtPole(GetCoordinate(node, axis.Index)))
                    node = SetCoordinate(node, axis.Index ^ 1, GetCoordinate(neighbor, axis.Index ^ 1));
            return node;
        }

        internal void PlacePoleEnds(List<SurfaceIntersectionSample> run)
        {
            Place(0, 1, 2);
            Place(run.Count - 1, run.Count - 2, run.Count - 3);

            void Place(int end, int next, int following)
            {
                var node = run[end];
                var near = run[next];
                foreach (var axis in _axes)
                {
                    var at = GetCoordinate(node, axis.Index);
                    if (!axis.IsAtPole(at))
                        continue;
                    var along = _axes[axis.Index ^ 1];
                    var x = GetCoordinate(near, along.Index);
                    if ((uint)following < (uint)run.Count)
                    {
                        var far = run[following];
                        var rx = node.Point.OffsetFrom(near.Point).Length;
                        var ry = node.Point.OffsetFrom(far.Point).Length;
                        if (ry > rx && rx > 0)
                            x -= (GetCoordinate(far, along.Index) - x) * rx / (ry - rx);
                    }
                    node = SetCoordinate(node, along.Index, along.Range.Clamp(x));
                }
                run[end] = node;
            }
        }

        private SurfaceIntersectionSample SnapPole(SurfaceIntersectionSample node)
        {
            foreach (var axis in _axes)
            {
                var coordinate = GetCoordinate(node, axis.Index);
                var bound = axis.Range.Length * 1e-5;
                if (axis.PoleMinimum && coordinate - axis.Range.Min <= bound)
                    Snap(axis, axis.Range.Min);
                if (axis.PoleMaximum && axis.Range.Max - coordinate <= bound)
                    Snap(axis, axis.Range.Max);
            }
            return node;

            void Snap(TraceAxis axis, double value)
            {
                var on = SetCoordinate(node, axis.Index, value);
                var pole = Evaluate(on, axis.Index / 2);
                if (node.Point.OffsetFrom(pole).Length <= tolerance && Evaluate(node, axis.Index / 2).OffsetFrom(pole).Length <= tolerance)
                    node = on;
            }
        }

        private bool TryFindPole(SurfaceIntersectionSample a, SurfaceIntersectionSample b, out SurfaceIntersectionSample end,
            out SurfaceIntersectionSample start)
        {
            foreach (var axis in _axes)
            {
                if (axis.PoleMinimum && TryFind(axis, axis.Range.Min, out end, out start) ||
                    axis.PoleMaximum && TryFind(axis, axis.Range.Max, out end, out start))
                    return true;
            }
            end = start = default;
            return false;

            bool TryFind(TraceAxis axis, double at, out SurfaceIntersectionSample incoming, out SurfaceIntersectionSample outgoing)
            {
                incoming = outgoing = default;
                var s = axis.Index / 2;
                var along = _axes[axis.Index ^ 1];
                var aDistance = Math.Abs(GetCoordinate(a, axis.Index) - at);
                var bDistance = Math.Abs(GetCoordinate(b, axis.Index) - at);
                var swing = Math.Abs(GetCoordinate(a, along.Index) - GetCoordinate(b, along.Index));
                if (aDistance <= axis.BoundarySlack || bDistance <= axis.BoundarySlack ||
                    Math.Max(aDistance, bDistance) > .1 * axis.Range.Length || swing <= .25 * along.Range.Length)
                    return false;
                var on = SetCoordinate(a, axis.Index, at);
                var point = Evaluate(on, s);
                if (!StaysOnStep(a, b, point, 1.05))
                    return false;
                var o = 1 - s;
                var other = _charts[o].Surface;
                var domain = other.ActiveSurfaceBounds;
                var guess = Interpolate(a, Unwrap(b, a), aDistance / (aDistance + bDistance));
                var hint = GetParameters(Fold(guess, a), o);
                if (!_charts[o].TryPlacePoint(point, out var uv, hint) || !CanUse(uv))
                {
                    if (!other.TryDropPointFromSeed(point, domain, hint, out var drop, normalizeTangents: true) ||
                        !(drop.Distance <= tolerance))
                        return false;
                    uv = drop.Parameters;
                }

                var node = WithParameters(on with { Point = point }, o, domain.Clamp(uv));
                incoming = Fold(node, a);
                outgoing = SetCoordinate(Fold(node, b), along.Index, GetCoordinate(b, along.Index));
                return true;

                bool CanUse(Point2d candidate)
                {
                    if (!domain.Contains(candidate, BoundaryFraction * domain.MaximumLength))
                        return false;
                    candidate = domain.Clamp(candidate);
                    return point.OffsetFrom(other.Evaluate(candidate.X, candidate.Y)).Length <= tolerance;
                }
            }
        }

        private List<SurfaceIntersectionSample> InsertKnots(List<SurfaceIntersectionSample> run)
        {
            var result = new List<SurfaceIntersectionSample>(run.Count) { run[0] };
            var hits = new List<(double Fraction, int Index, double Knot)>();
            for (var i = 1; i < run.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = run[i - 1];
                var b = run[i];
                hits.Clear();
                foreach (var axis in _axes)
                {
                    var x = GetCoordinate(a, axis.Index);
                    var y = GetCoordinate(b, axis.Index);
                    foreach (var knot in axis.Knots)
                        if (Math.Min(x, y) + axis.BoundarySlack < knot && knot < Math.Max(x, y) - axis.BoundarySlack)
                            hits.Add(((knot - x) / (y - x), axis.Index, knot));
                }
                hits.Sort(static (x, y) => x.Fraction.CompareTo(y.Fraction));
                foreach (var hit in hits)
                {
                    var guess = SetCoordinate(Interpolate(a, b, hit.Fraction), hit.Index, hit.Knot);
                    if (TrySettle(guess, hit.Index, out var node) && StaysOnStep(a, b, node.Point, 1.5) &&
                        node.Point.OffsetFrom(a.Point).Length > .001 * b.Point.OffsetFrom(a.Point).Length &&
                        node.Point.OffsetFrom(b.Point).Length > .001 * b.Point.OffsetFrom(a.Point).Length)
                        Add(node);
                }
                Add(b);
            }
            return result;

            void Add(SurfaceIntersectionSample node)
            {
                if (node.Point.OffsetFrom(result[^1].Point).Length > tolerance * 1e-6)
                    result.Add(node);
            }
        }

        private bool TrySettle(SurfaceIntersectionSample seed, int held, out SurfaceIntersectionSample settled)
        {
            settled = default;
            var s = held / 2;
            var o = 1 - s;
            var current = seed;
            var bestGap = double.PositiveInfinity;
            for (var step = 0; step <= 8; step++)
            {
                if (!TryReadTraceJet(_charts[s].Surface, GetParameters(current, s), allowContinuation: true, out var a, requireNormal: false) ||
                    !TryReadTraceJet(_charts[o].Surface, GetParameters(current, o), allowContinuation: true, out var b, requireNormal: false))
                    break;
                var delta = b.Point.OffsetFrom(a.Point);
                var gap = delta.Length;
                if (!(gap < bestGap))
                    break;
                bestGap = gap;
                settled = current with { Point = a.Point.Along(delta, .5) };
                if (gap == 0 || step == 8)
                    break;
                var free = held ^ 1;
                var tangent = (free & 1) == 0 ? a.U : a.V;
                if (!tangent.TryGetLengthAndDirection(out var l0, out var c0) ||
                    !b.U.Scale(-1).TryGetLengthAndDirection(out var l1, out var c1) ||
                    !b.V.Scale(-1).TryGetLengthAndDirection(out var l2, out var c2))
                    break;
                var cross = c1.Cross(c2);
                var det = c0.Dot(cross);
                if (Math.Abs(det) <= 1e-14)
                    break;
                current = SetCoordinate(current, free, GetCoordinate(current, free) + delta.Dot(cross) / det / l0);
                var uv = GetParameters(current, o);
                current = WithParameters(current, o, new(uv.X + delta.Dot(c2.Cross(c0)) / det / l1,
                    uv.Y + delta.Dot(c0.Cross(c1)) / det / l2));
            }
            if (!(bestGap <= tolerance / 4))
                return false;
            foreach (var axis in _axes)
                if (!axis.Range.Contains(GetCoordinate(settled, axis.Index), axis.BoundarySlack))
                    return false;
            settled = Bound(settled);
            return true;
        }

        internal static bool IsCorner(SurfaceIntersectionSample a, SurfaceIntersectionSample b, SurfaceIntersectionSample c) =>
            b.Point.OffsetFrom(a.Point).TryNormalizeDirection(out var incoming) &&
            c.Point.OffsetFrom(b.Point).TryNormalizeDirection(out var outgoing) && incoming.Dot(outgoing) < CornerCosine;

        private static void SplitAtCorners(List<SurfaceIntersectionSample> run, List<List<SurfaceIntersectionSample>> output)
        {
            var start = 0;
            for (var i = 1; i + 1 < run.Count; i++)
                if (IsCorner(run[i - 1], run[i], run[i + 1]))
                {
                    output.Add(run.GetRange(start, i - start + 1));
                    start = i;
                }
            if (start + 1 < run.Count)
                output.Add(start == 0 ? run : run.GetRange(start, run.Count - start));
        }

        private SurfaceIntersectionSample Unwrap(SurfaceIntersectionSample node, SurfaceIntersectionSample toward)
        {
            foreach (var axis in _axes)
                if (axis.Periodic)
                {
                    var x = GetCoordinate(node, axis.Index);
                    var turns = Math.Round((x - GetCoordinate(toward, axis.Index)) / axis.Range.Length, MidpointRounding.AwayFromZero);
                    node = SetCoordinate(node, axis.Index, x - turns * axis.Range.Length);
                }
            return node;
        }

        private SurfaceIntersectionSample Fold(SurfaceIntersectionSample node, SurfaceIntersectionSample toward)
        {
            foreach (var axis in _axes)
                if (axis.Periodic)
                {
                    var x = GetCoordinate(node, axis.Index);
                    var range = axis.Range;
                    var offset = (x - range.Min) % range.Length;
                    var folded = range.Min + (offset < 0 ? offset + range.Length : offset);
                    if (axis.IsAtBoundary(folded))
                        folded = GetCoordinate(toward, axis.Index) < range.Midpoint ? range.Min : range.Max;
                    node = SetCoordinate(node, axis.Index, range.Clamp(folded));
                }
            return node;
        }

        internal Point3d ReadFitPoint(int side, Point2d uv) => _charts[side].EvaluateIntersectionSource(uv);

        internal bool TryReadFitJet(int side, Point2d uv, Point2d toward, out TraceJet jet)
        {
            var chart = _charts[side];
            var domain = chart.Surface.ActiveSurfaceBounds;
            jet = default;
            if (!uv.IsFinite || !domain.Contains(uv))
                return false;
            var sideU = ReadSide(uv.X, toward.X, domain.Min.X, domain.Max.X);
            var sideV = ReadSide(uv.Y, toward.Y, domain.Min.Y, domain.Max.Y);
            if (chart.HomogeneousSource is not { } source)
                return TryReadTraceJet(chart.SourceSurface, uv, allowContinuation: false, out jet, sideU, sideV);

            Span<Vector3d> partials = stackalloc Vector3d[2];
            try
            {
                var point = source.EvaluateDerivatives(uv.X, uv.Y, 1, partials, sideU, sideV);
                if (!point.IsFinite || !partials[0].TryNormalizeDirection(out var v) ||
                    !partials[1].TryNormalizeDirection(out var u) || !u.Cross(v).TryNormalizeDirection(out var normal))
                    return false;
                jet = new(point, partials[1], partials[0], normal);
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }

            static SplineKnotSide ReadSide(double at, double toward, double low, double high) =>
                at == low || at != high && toward > at ? SplineKnotSide.Right : SplineKnotSide.Left;
        }

        private Point3d Evaluate(SurfaceIntersectionSample node, int side)
        {
            var uv = GetParameters(node, side);
            return _charts[side].Surface.Evaluate(uv.X, uv.Y);
        }

        private SurfaceIntersectionSample Bound(SurfaceIntersectionSample node) => node with
        {
            FirstParameters = first.Surface.ActiveSurfaceBounds.Clamp(node.FirstParameters),
            SecondParameters = second.Surface.ActiveSurfaceBounds.Clamp(node.SecondParameters),
        };

        private static SurfaceIntersectionSample Shift(SurfaceIntersectionSample node, SurfaceIntersectionSample from,
            SurfaceIntersectionSample to) => node with
        {
            FirstParameters = node.FirstParameters.Along(to.FirstParameters.OffsetFrom(from.FirstParameters), 1),
            SecondParameters = node.SecondParameters.Along(to.SecondParameters.OffsetFrom(from.SecondParameters), 1),
        };

        private static bool StaysOnStep(SurfaceIntersectionSample a, SurfaceIntersectionSample b, Point3d point, double factor) =>
            point.OffsetFrom(a.Point).Length + point.OffsetFrom(b.Point).Length <= factor * b.Point.OffsetFrom(a.Point).Length;

        private static SurfaceIntersectionSample Interpolate(SurfaceIntersectionSample a, SurfaceIntersectionSample b, double f) =>
            new(a.Point.Along(b.Point.OffsetFrom(a.Point), f),
                a.FirstParameters.Along(b.FirstParameters.OffsetFrom(a.FirstParameters), f),
                a.SecondParameters.Along(b.SecondParameters.OffsetFrom(a.SecondParameters), f));

        private static Point2d GetParameters(SurfaceIntersectionSample node, int side) =>
            side == 0 ? node.FirstParameters : node.SecondParameters;

        private static SurfaceIntersectionSample WithParameters(SurfaceIntersectionSample node, int side, Point2d uv) =>
            side == 0 ? node with { FirstParameters = uv } : node with { SecondParameters = uv };

        private static double GetCoordinate(SurfaceIntersectionSample node, int index)
        {
            var uv = GetParameters(node, index / 2);
            return (index & 1) == 0 ? uv.X : uv.Y;
        }

        private static SurfaceIntersectionSample SetCoordinate(SurfaceIntersectionSample node, int index, double value)
        {
            var side = index / 2;
            var uv = GetParameters(node, side);
            return WithParameters(node, side, (index & 1) == 0 ? new(value, uv.Y) : new(uv.X, value));
        }

        private static TraceAxis ReadAxis(PreparedSplineIntersectionPatch chart, int index)
        {
            var u = (index & 1) == 0;
            var surface = chart.Surface;
            var domain = surface.ActiveSurfaceBounds;
            var range = u ? domain.U : domain.V;
            var knots = new List<double>();
            var slack = BoundaryFraction * range.Length;
            foreach (var knot in u ? surface.KnotsU : surface.KnotsV)
                if (knot > range.Min + slack && knot < range.Max - slack && (knots.Count == 0 || knot != knots[^1]))
                    knots.Add(knot);
            return new(index, range, (chart.ClosedDirections & (u ? SurfaceSeamDirections.U : SurfaceSeamDirections.V)) != 0,
                (chart.CollapsedSides & (u ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MinimumV)) != 0,
                (chart.CollapsedSides & (u ? SurfaceBoundarySides.MaximumU : SurfaceBoundarySides.MaximumV)) != 0,
                knots.ToArray());
        }

        private readonly record struct TraceAxis(int Index, ParameterInterval Range, bool Periodic, bool PoleMinimum,
            bool PoleMaximum, double[] Knots)
        {
            internal double BoundarySlack => BoundaryFraction * Range.Length;

            internal bool IsAtBoundary(double x) => Math.Abs(x - Range.Min) <= BoundarySlack || Math.Abs(x - Range.Max) <= BoundarySlack;

            internal bool IsAtPole(double x) => PoleMinimum && Math.Abs(x - Range.Min) <= BoundarySlack ||
                PoleMaximum && Math.Abs(x - Range.Max) <= BoundarySlack;
        }
    }
}
