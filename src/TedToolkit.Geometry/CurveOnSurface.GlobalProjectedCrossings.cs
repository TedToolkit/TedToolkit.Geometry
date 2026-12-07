// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the global surface-projected crossing operation in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    /// <summary>Searches bounded curve spans for crossings along the supporting surface's normals.</summary>
    /// <param name="spatialCurve">A spline with finite projection, a cubic Hermite curve, an analytic line, or a bounded conic.</param>
    /// <param name="tolerance">A finite nonnegative model-space tolerance for the tangential residual.</param>
    /// <param name="spatialInterval">The closed interval on the spatial curve, or null for its finite natural domain.</param>
    /// <param name="traceInterval">The closed interval on this trace, or null for its natural domain.</param>
    /// <returns>Crossings in increasing spatial and then trace parameter order.</returns>
    /// <remarks>
    /// The solver uses bounds on the two tangential equations in each span pair before local refinement.
    /// Normal offsets can have either sign. A trace or spatial interval can collapse to one parameter.
    /// On an affine support or a certified conic ruling, a coincident projected span contributes a representative.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or either interval is invalid.</exception>
    /// <exception cref="NotSupportedException">The spatial curve has no supported exact enclosure.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be bounded or the roots cannot be isolated within the search budget.</exception>
    public SurfaceProjectedCrossing[] IntersectAlongSurfaceNormals(ICurve3d spatialCurve, double tolerance = 1e-8,
        ParameterInterval? spatialInterval = null, ParameterInterval? traceInterval = null)
    {
        ArgumentNullException.ThrowIfNull(spatialCurve);
        ValidateCrossingTolerance(tolerance);
        var spatial = CurveGapQueries.ValidateInterval(spatialCurve, spatialInterval, nameof(spatialInterval));
        var embedded = CurveGapQueries.ValidateInterval(this, traceInterval, nameof(traceInterval));
        if (TryIntersectAlongConstantNormal(spatialCurve, spatial, embedded, out var constantNormal))
            return constantNormal;
        var hits = SearchSurfaceCrossings(spatialCurve, spatial, embedded, tolerance, 200_000, out var complete);
        return complete ? hits : throw new ArithmeticException("The projected crossing intervals could not be isolated within the subdivision budget.");
    }

    internal static bool CanEncloseSpatialCrossings(ICurve3d curve) =>
        curve is BSplineCurve or HomogeneousBSplineCurve or HermiteCurve3d or Parabola3d or Line3d or LineSegment3d ||
        GetConicBounds(curve) is not null;

    internal SurfaceProjectedCrossing[] SearchSurfaceCrossings(ICurve3d spatialCurve, ParameterInterval spatial,
        ParameterInterval embedded, double tolerance, int subdivisionBudget, out bool complete, Point3d? normalOrigin = null,
        IReadOnlyList<SplineCurveOverlap>? overlaps = null)
    {
        var spatialPieces = ReadSpatialCrossingPieces(spatialCurve, spatial);
        var tracePieces = ReadTraceCrossingPieces(embedded);
        if (overlaps is { Count: > 0 })
        {
            spatialPieces = SplitAtOverlapEnds(spatialPieces,
                overlaps.SelectMany(range => new[] { range.FirstParameters.Min, range.FirstParameters.Max }));
            tracePieces = SplitAtOverlapEnds(tracePieces,
                overlaps.SelectMany(range => new[] { range.SecondStartParameter, range.SecondEndParameter }));
        }
        var union = Surface.GetControlNetBounds();
        if (normalOrigin is { } center)
            union = union.Include(center);
        foreach (var piece in spatialPieces)
            union = union.Include(piece.Bounds.Min).Include(piece.Bounds.Max);
        var origin = union.Min.Midpoint(union.Max);
        var magnitude = Math.Max(union.Min.OffsetFrom(origin).MaximumMagnitude, union.Max.OffsetFrom(origin).MaximumMagnitude);
        var search = new GlobalSurfaceCrossingSearch(this, spatialCurve, spatial, embedded, tolerance,
            magnitude == 0 ? 1 : magnitude, origin, subdivisionBudget, normalOrigin);
        return search.Run(spatialPieces, tracePieces, overlaps, out complete);
    }

    private static CrossingPiece[] SplitAtOverlapEnds(CrossingPiece[] pieces, IEnumerable<double> parameters)
    {
        var cuts = parameters.Distinct().Order().ToArray();
        var result = new List<CrossingPiece>(pieces.Length + cuts.Length);
        foreach (var piece in pieces)
        {
            var remaining = piece;
            foreach (var cut in cuts)
            {
                if (!(remaining.Interval.Min < cut && cut < remaining.Interval.Max))
                    continue;
                var (first, last) = remaining.Split(cut);
                result.Add(first);
                remaining = last;
            }
            result.Add(remaining);
        }
        return result.ToArray();
    }

    private static CrossingPiece[] ReadSpatialCrossingPieces(ICurve3d curve, ParameterInterval interval)
    {
        if (interval.Length == 0)
        {
            var side = CurveGapQueries.SampleSide(curve, interval, interval.Min);
            return [new(null, interval, new(curve.Evaluate(interval.Min, side)))];
        }

        if (curve is HomogeneousBSplineCurve homogeneous)
            return ReadHomogeneousPieces(homogeneous, interval);
        if (GetConicBounds(curve) is { } bound)
            return [new(null, interval, bound(interval), bound)];

        var spline = curve switch
        {
            BSplineCurve bSpline => bSpline,
            HermiteCurve3d hermite => hermite.ToBSplineCurve(),
            Parabola3d parabola => parabola.WithDomain(interval).ToBSplineCurve(),
            Line3d or LineSegment3d => new BSplineCurve(1, [curve.Evaluate(interval.Min), curve.Evaluate(interval.Max)],
                [interval.Min, interval.Min, interval.Max, interval.Max]),
            _ => throw new NotSupportedException("The spatial curve has no supported exact enclosure."),
        };
        return ExtractCrossingPieces(spline, KnotCuts(spline.Knots, interval));
    }

    private static List<double> KnotCuts(ReadOnlySpan<double> knots, ParameterInterval interval)
    {
        var cuts = new List<double> { interval.Min };
        foreach (var knot in knots)
            if (cuts[^1] < knot && knot < interval.Max)
                cuts.Add(knot);
        cuts.Add(interval.Max);
        return cuts;
    }

    private static CrossingPiece[] ReadHomogeneousPieces(HomogeneousBSplineCurve homogeneous, ParameterInterval interval)
    {
        homogeneous.ValidateFiniteProjection(interval);
        var cuts = KnotCuts(homogeneous.Knots, interval);
        var pieces = new List<CrossingPiece>();
        var pending = new Stack<(HomogeneousBSplineCurve Curve, int Depth)>();
        for (var i = 0; i < cuts.Count - 1; i++)
        {
            pending.Push((homogeneous.Extract(new(cuts[i], cuts[i + 1])), 0));
            while (pending.TryPop(out var item))
            {
                if (item.Curve.TryToBSplineCurve(out var cartesian))
                {
                    pieces.Add(new(cartesian));
                    continue;
                }
                var range = new ParameterInterval(item.Curve.DomainStart, item.Curve.DomainEnd);
                if (item.Curve.Degree == 0)
                {
                    var point = item.Curve.Evaluate(range.Min);
                    pieces.Add(new(new BSplineCurve(1, [point, point], [range.Min, range.Min, range.Max, range.Max])));
                    continue;
                }
                var middle = range.Evaluate(.5);
                if (item.Depth == 32 || !(range.Min < middle && middle < range.Max))
                    throw new ArithmeticException("A homogeneous crossing span could not be enclosed by positive-weight pieces.");
                var (left, right) = item.Curve.Split(middle);
                pending.Push((right, item.Depth + 1));
                pending.Push((left, item.Depth + 1));
            }
        }
        return pieces.ToArray();
    }

    private CrossingPiece[] ReadTraceCrossingPieces(ParameterInterval interval)
    {
        if (interval.Length == 0)
        {
            var uv = EvaluateUv(interval.Min, CurveGapQueries.SampleSide(this, interval, interval.Min));
            return [new(null, interval, new(new Point3d(uv.X, uv.Y, 0)))];
        }

        var cuts = new List<double> { interval.Min };
        foreach (var site in ReadBreakSites())
            if (interval.Min < site.Break.Parameter && site.Break.Parameter < interval.Max)
                cuts.Add(site.Break.Parameter);
        cuts.Add(interval.Max);
        return ExtractCrossingPieces(ParameterCurve, cuts);
    }

    private static CrossingPiece[] ExtractCrossingPieces(BSplineCurve curve, List<double> cuts)
    {
        var result = new CrossingPiece[cuts.Count - 1];
        for (var i = 0; i < result.Length; i++)
            result[i] = new CrossingPiece(curve.Extract(new(cuts[i], cuts[i + 1])));
        return result;
    }

    private readonly record struct CrossingPiece(BSplineCurve? Curve, ParameterInterval Interval, Bounds3d Bounds,
        Func<ParameterInterval, Bounds3d>? Enclose = null)
    {
        public CrossingPiece(BSplineCurve curve) : this(curve, new(curve.DomainStart, curve.DomainEnd), ControlBounds(curve))
        {
        }

        public (CrossingPiece Left, CrossingPiece Right) Split(double middle)
        {
            if (Curve is { } spline)
            {
                var (left, right) = spline.Split(middle);
                return (new(left), new(right));
            }
            var lower = new ParameterInterval(Interval.Min, middle);
            var upper = new ParameterInterval(middle, Interval.Max);
            return (new(null, lower, Enclose!(lower), Enclose), new(null, upper, Enclose(upper), Enclose));
        }

        private static Bounds3d ControlBounds(BSplineCurve curve)
        {
            var box = Bounds3d.Empty;
            foreach (var point in curve.ControlPoints)
                box = box.Include(point);
            return box;
        }
    }

    private sealed class GlobalSurfaceCrossingSearch(CurveOnSurface trace, ICurve3d curve, ParameterInterval spatialInterval,
        ParameterInterval traceInterval, double tolerance, double scale, Point3d origin, int subdivisionBudget, Point3d? normalOrigin)
    {
        private const int MaximumDepth = 26;
        private const double IsolationWidth = 1d / (1 << MaximumDepth);
        private readonly BSplineSurface.NormalProjectionBounds _bounds = new(trace.Surface, scale, origin, normalOrigin);
        private readonly List<SurfaceProjectedCrossing> _hits = [];
        private readonly List<SurfaceProjectedCrossing> _pairHits = [];
        private int _remaining = subdivisionBudget;

        public SurfaceProjectedCrossing[] Run(CrossingPiece[] spatial, CrossingPiece[] embedded,
            IReadOnlyList<SplineCurveOverlap>? overlaps, out bool complete)
        {
            complete = true;
            foreach (var a in spatial)
            {
                foreach (var b in embedded)
                {
                    if (Covered(a.Interval, b.Interval, overlaps))
                        continue;
                    _pairHits.Clear();
                    if (!Search(a, b))
                    {
                        complete = false;
                        break;
                    }
                    foreach (var hit in _pairHits)
                        Add(_hits, hit);
                }
                if (!complete)
                    break;
            }
            return _hits.OrderBy(hit => hit.Witness.FirstParameter).ThenBy(hit => hit.Witness.SecondParameter)
                .ThenBy(hit => hit.Witness.FirstSide).ThenBy(hit => hit.Witness.SecondSide).ToArray();
        }

        private static bool Covered(ParameterInterval a, ParameterInterval b, IReadOnlyList<SplineCurveOverlap>? overlaps) =>
            overlaps is not null && overlaps.Any(range => Covers(range.FirstParameters, a) &&
                Covers(new(range.SecondStartParameter, range.SecondEndParameter), b));

        private static bool Covers(ParameterInterval outer, ParameterInterval inner) =>
            outer.Min <= inner.Min && inner.Max <= outer.Max;

        private bool Search(CrossingPiece spatial, CrossingPiece embedded)
        {
            var problem = new SurfaceCrossingProblem(trace, curve, spatial.Interval, embedded.Interval, scale, normalOrigin);
            var cells = new Stack<(CrossingPiece Spatial, CrossingPiece Trace, int DepthT, int DepthS)>();
            cells.Push((spatial, embedded, 0, 0));
            while (cells.TryPop(out var cell))
            {
                if (_remaining-- == 0)
                    return false;
                var rectangle = trace.SurfaceDomain;
                var uv = new Bounds2d(
                    Math.Clamp(cell.Trace.Bounds.Min.X, rectangle.Min.X, rectangle.Max.X),
                    Math.Clamp(cell.Trace.Bounds.Min.Y, rectangle.Min.Y, rectangle.Max.Y),
                    Math.Clamp(cell.Trace.Bounds.Max.X, rectangle.Min.X, rectangle.Max.X),
                    Math.Clamp(cell.Trace.Bounds.Max.Y, rectangle.Min.Y, rectangle.Max.Y));
                if (!_bounds.MayContainCrossing(uv, cell.Spatial.Bounds))
                    continue;

                var t = cell.Spatial.Interval.Evaluate(.5);
                var s = cell.Trace.Interval.Evaluate(.5);
                var splitT = cell.DepthT < MaximumDepth && cell.Spatial.Interval.Min < t && t < cell.Spatial.Interval.Max;
                var splitS = cell.DepthS < MaximumDepth && cell.Trace.Interval.Min < s && s < cell.Trace.Interval.Max;
                if (!splitT && !splitS)
                {
                    if (problem.TrySolve(t, s, tolerance, out var hit, acceptWithinTolerance: false) &&
                        IsWithinCell(cell.Spatial.Interval, hit.Witness.FirstParameter) &&
                        IsWithinCell(cell.Trace.Interval, hit.Witness.SecondParameter))
                        Add(_pairHits, hit);
                    continue;
                }
                if (splitT && (!splitS || cell.DepthT <= cell.DepthS))
                {
                    var (left, right) = cell.Spatial.Split(t);
                    cells.Push((right, cell.Trace, cell.DepthT + 1, cell.DepthS));
                    cells.Push((left, cell.Trace, cell.DepthT + 1, cell.DepthS));
                }
                else
                {
                    var (left, right) = cell.Trace.Split(s);
                    cells.Push((cell.Spatial, right, cell.DepthT, cell.DepthS + 1));
                    cells.Push((cell.Spatial, left, cell.DepthT, cell.DepthS + 1));
                }
            }
            return true;
        }

        private void Add(List<SurfaceProjectedCrossing> hits, SurfaceProjectedCrossing hit)
        {
            var witness = hit.Witness;
            for (var i = 0; i < hits.Count; i++)
            {
                var existing = hits[i];
                var previous = existing.Witness;
                if (Math.Abs(previous.FirstParameter - witness.FirstParameter) > spatialInterval.Length * IsolationWidth * 2 ||
                    Math.Abs(previous.SecondParameter - witness.SecondParameter) > traceInterval.Length * IsolationWidth * 2)
                    continue;
                var floor = Math.Max(tolerance, scale * CrossingRoundoff);
                if ((previous.FirstSide != witness.FirstSide && previous.FirstPoint.OffsetFrom(witness.FirstPoint).Length > floor) ||
                    (previous.SecondSide != witness.SecondSide && previous.SecondPoint.OffsetFrom(witness.SecondPoint).Length > floor) ||
                    Math.Abs(existing.SignedNormalDistance - hit.SignedNormalDistance) > floor)
                    continue;
                if (hit.TangentialResidual < existing.TangentialResidual)
                    hits[i] = hit;
                return;
            }
            hits.Add(hit);
        }

        private static bool IsWithinCell(ParameterInterval cell, double parameter)
        {
            var allowance = CrossingRoundoff * Math.Max(Math.Abs(cell.Min), Math.Abs(cell.Max));
            return cell.Min - allowance <= parameter && parameter <= cell.Max + allowance;
        }
    }
}
