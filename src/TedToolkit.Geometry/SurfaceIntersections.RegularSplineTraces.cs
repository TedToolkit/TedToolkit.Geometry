// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular Bézier pair route in ssi/src/intersect.rs and solidcore-ssi/src/lib.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The fitted pieces, isolated contacts and junctions found in two bounded spline charts.</summary>
public sealed class SplineTraceIntersection
{
    internal SplineTraceIntersection(FittedSplineIntersectionTrace[] curves, SurfaceIntersectionSample[] points,
        SurfaceIntersectionSample[] junctions) =>
        (Curves, Points, Junctions) = (curves, points, junctions);

    /// <summary>The spatial and paired UV pieces with their sampled deviation.</summary>
    public ReadOnlyMemory<FittedSplineIntersectionTrace> Curves { get; }

    /// <summary>Isolated contacts in the working rectangles.</summary>
    public ReadOnlyMemory<SurfaceIntersectionSample> Points { get; }

    /// <summary>Witnesses where branches cross or meet.</summary>
    public ReadOnlyMemory<SurfaceIntersectionSample> Junctions { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Traces intersections of two positive-weight spline charts and fits the paired UV curves.</summary>
    /// <param name="first">The first spline chart and its working rectangle.</param>
    /// <param name="second">The second spline chart and its working rectangle.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for sampled lift error and feature resolution.</param>
    /// <param name="intersection">The result on success. Disjoint charts give an empty result.</param>
    /// <param name="cancellationToken">Cancels cell search and fitting.</param>
    /// <returns>True if the search and fitting resolved the pair.</returns>
    /// <remarks>
    /// The search rejects separated cells, traces boundary roots in transverse cells and uses local directional
    /// fields to resolve some contacts of free-form charts.
    /// An authored plane can cut a sphere or a fitted quadric in a closed conic.
    /// An authored or fitted support enables implicit tracing, including isolated touches, junctions and
    /// the boundary of a shared region on a certified common support. Higher-degree fits are tried after
    /// an unresolved regular search. Unresolved searches return false.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A chart is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryIntersectSplineTraces(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        double tolerance, [NotNullWhen(true)] out SplineTraceIntersection? intersection, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        return TryIntersectSplinePair(first, second, tolerance, null, out intersection, cancellationToken);
    }

    private static bool TryIntersectSplinePair(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        double tolerance, SplinePatchSearchState? state, [NotNullWhen(true)] out SplineTraceIntersection? intersection,
        CancellationToken cancellationToken)
    {
        intersection = null;
        try
        {
            if (TryTraceClosedQuadricPair(first, second, tolerance, state, cancellationToken, out intersection))
                return true;
            var a = SplineIntersectionEquation.ReadAnalytic(first.AnalyticSupport);
            var b = SplineIntersectionEquation.ReadAnalytic(second.AnalyticSupport);
            var bothSplines = a.Degree == 0 && b.Degree == 0;
            var allowCoincidence = true;
            if (bothSplines)
            {
                var firstBox = first.IntersectionHull;
                var secondBox = second.IntersectionHull;
                var settings = ReadSplineTraceSettings(firstBox, secondBox, tolerance);
                if (!settings.IsValid)
                {
                    state?.Fail(SplinePatchSearchFailureKind.NumericalFailure);
                    return false;
                }
                if (firstBox.IsDisjointFrom(secondBox, settings.Padding))
                {
                    intersection = new([], [], []);
                    return true;
                }
                if (!RequiresOriginalCoincidenceSource(first) && !RequiresOriginalCoincidenceSource(second) &&
                    SplinePairSection.ReadExactOverlap(first.Surface, second.Surface, tolerance, cancellationToken)
                    is { } overlap && TraceBoundedOverlap(first.Surface, second.Surface, overlap, tolerance,
                        cancellationToken) is { } boundary)
                {
                    intersection = boundary;
                    return true;
                }
                var exact = CertifyPreparedExactCoincidence(first, second, cancellationToken);
                if (exact is { } proof && TryTracePreparedExactCoincidence(first, second, proof, tolerance,
                    cancellationToken, out intersection))
                    return true;
                // Values may collide after projecting or restricting the source. In that case the
                // general solver can continue, but a fitted equation on nominal copies cannot certify a region.
                allowCoincidence = exact.HasValue || !HasProjectedCoincidence(first, second, cancellationToken);
                _ = TryFit(first, 2, out a);
                _ = TryFit(second, 2, out b);
            }
            if (TryTraceImplicitPair(first, second, a, b, tolerance, state, cancellationToken, out intersection, allowCoincidence))
                return true;

            var regular = new SplinePairSection(first.SourceSurface, first.Surface.ActiveSurfaceBounds,
                second.SourceSurface, second.Surface.ActiveSurfaceBounds, tolerance, useTrimBoundaries: false);
            if (regular.TryTraceRegularPair(first, second, state, cancellationToken, out intersection))
                return true;
            if (state?.Failure?.Kind == SplinePatchSearchFailureKind.CellPairBudgetExceeded)
                return false;
            if (!bothSplines || a.Degree > 0 || b.Degree > 0)
                return false;

            // When neither low-degree fit succeeds, try the pole-bearing side first, with B winning ties.
            var fitFirst = first.CollapsedSides != SurfaceBoundarySides.None && second.CollapsedSides == SurfaceBoundarySides.None;
            var high = SplineAlgebraicForm.MaximumDegree;
            if (fitFirst && TryFit(first, high, out a) &&
                TryTraceImplicitPair(first, second, a, b, tolerance, state, cancellationToken, out intersection, allowCoincidence))
                return true;
            if (TryFit(second, high, out b) &&
                TryTraceImplicitPair(first, second, default, b, tolerance, state, cancellationToken, out intersection, allowCoincidence))
                return true;
            return !fitFirst && TryFit(first, high, out a) &&
                TryTraceImplicitPair(first, second, a, default, tolerance, state, cancellationToken, out intersection, allowCoincidence);
        }
        catch (SplineTraceContinuationException error)
        {
            state?.Fail(SplinePatchSearchFailureKind.TraceContinuationFailed, error.Location);
            return false;
        }
        catch (ArithmeticException)
        {
            state?.Fail(SplinePatchSearchFailureKind.NumericalFailure);
            return false;
        }

        bool TryFit(PreparedSplineIntersectionPatch patch, int degree, out SplineIntersectionEquation equation)
        {
            var fitted = patch.TryFitAlgebraicSupport(out var form, degree, cancellationToken);
            equation = fitted ? new(form!) : default;
            return fitted;
        }
    }

    private static SplineTraceSettings ReadSplineTraceSettings(Bounds3d a, Bounds3d b, double tolerance)
    {
        var size = a.Include(b.Min).Include(b.Max).Size.Length;
        var magnitude = Math.Max(a.MaximumMagnitude, b.MaximumMagnitude);
        const double epsilon = 2.220446049250313e-16;
        var resolution = Math.Min(1e-5 * size, tolerance);
        var grazing = 8 * Math.Sqrt(epsilon * magnitude);
        var link = Math.Min(tolerance / 4, Math.Max(.01 * resolution, grazing));
        return new(size, resolution, link, 1024 * epsilon * magnitude);
    }

    private static bool TryFitJoinedSplineTraces(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        SurfaceIntersectionTrace[] joined, double tolerance, CancellationToken cancellationToken, out FittedSplineIntersectionTrace[] fitted)
    {
        fitted = [];
        var fits = new List<FittedSplineIntersectionTrace>(joined.Length);
        BSplineSurface[] a = [first.Surface];
        BSplineSurface[] b = [second.Surface];
        foreach (var curve in joined)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var dense = DensifyTrace(a, b, curve.Points.Span, curve.IsClosed, .02);
            var samples = Array.ConvertAll(dense, static point => point.Sample);
            if (!TryFitSplineTracePieces(first, second, samples, tolerance, out var parts, curve.IsClosed, cancellationToken))
                return false;
            fits.AddRange(parts);
        }
        fitted = fits.ToArray();
        return true;
    }

    private readonly record struct SplineTraceSettings(double Size, double Resolution, double Link, double Padding)
    {
        internal bool IsValid => Size > 0 && double.IsFinite(Size) && Resolution > 0 && Link > 0;
    }

    private sealed partial class SplinePairSection
    {
        internal bool TryTraceRegularPair(PreparedSplineIntersectionPatch a, PreparedSplineIntersectionPatch b,
            SplinePatchSearchState? state, CancellationToken cancellationToken,
            [NotNullWhen(true)] out SplineTraceIntersection? intersection)
        {
            intersection = null;
            if (HaveIdenticalSplineCharts(a.Surface, b.Surface))
            {
                state?.Fail(SplinePatchSearchFailureKind.UnresolvedCell,
                    first.Evaluate(firstDomain.Midpoint.X, firstDomain.Midpoint.Y));
                return false;
            }
            var settings = ReadSplineTraceSettings(a.IntersectionHull, b.IntersectionHull, tolerance);
            if (!settings.IsValid)
            {
                state?.Fail(SplinePatchSearchFailureKind.NumericalFailure);
                return false;
            }

            var piecesA = ReadCells(a);
            var piecesB = ReadCells(b);
            var localReach = a.AnalyticSupport is null && b.AnalyticSupport is null ? settings.Size / 16 : 0;
            var resolution = state?.MinimumCellSize ?? settings.Resolution;
            foreach (var cellA in piecesA)
            foreach (var cellB in piecesB)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (cellA.Hull.IsDisjointFrom(cellB.Hull, settings.Padding))
                    continue;
                if (state is not null)
                    state.CandidateCellPairs++;
                if (!SearchRegularCells(cellA, cellB, resolution, settings.Padding, localReach, 0, state, cancellationToken))
                    return false;
            }

            var arcs = new List<ReadOnlyMemory<SurfaceIntersectionTracePoint>>(_segments.Count);
            var grouped = ReadTracedIsolines(out var isolines);
            foreach (var trace in isolines)
                if (!AddArc(trace.Sites, trace.IsTangent))
                    return false;
            for (var i = 0; i < _segments.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var segment = _segments[i];
                if (!grouped.Contains(i) && !AddArc(segment.Samples ?? [segment.Start, segment.Middle, segment.End], segment.IsTangent))
                    return false;
            }

            var junctions = new List<SurfaceIntersectionSample>();
            foreach (var site in _localJunctions)
            {
                var sample = Witness(site);
                if (!junctions.Any(existing => existing.Point.OffsetFrom(sample.Point).Length <= settings.Link))
                    junctions.Add(sample);
            }
            if (state is not null)
                state.ArcsBeforeAssembly += arcs.Count;
            var joined = JoinSplineIntersectionArcs(arcs, junctions.Select(static q => q.Point).ToArray(),
                settings.Link, settings.Resolution, cancellationToken);
            if (!TryFitJoinedSplineTraces(a, b, joined, tolerance, cancellationToken, out var fits))
            {
                state?.Fail(SplinePatchSearchFailureKind.FitFailed, joined[0].Points.Span[0].Sample.Point);
                return false;
            }

            foreach (var candidate in _contactCandidates)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!_segments.Any(segment => SameSite(segment.Start, candidate) || SameSite(segment.End, candidate)))
                    AddContact(candidate);
            }
            RecoverStationaryContacts(fits, cancellationToken);
            intersection = new(fits, _points.ToArray(), junctions.ToArray());
            return true;

            bool AddArc(SectionUvPair[] trace, bool tangent)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var arc = Array.ConvertAll(trace, site => new SurfaceIntersectionTracePoint(Witness(site), 0, 0));
                var chord = arc[^1].Sample.Point.OffsetFrom(arc[0].Sample.Point);
                var witness = arc[arc.Length / 2].Sample;
                if (chord.Length <= settings.Link && witness.Point.OffsetFrom(arc[0].Sample.Point).Length <= settings.Link)
                    return true;
                if (tangent)
                {
                    var keep = new List<SurfaceIntersectionTracePoint> { arc[0] };
                    foreach (var node in arc.AsSpan(1, arc.Length - 2))
                        if (node.Sample.Point.OffsetFrom(keep[^1].Sample.Point).Length > 2 * settings.Link &&
                            node.Sample.Point.OffsetFrom(arc[^1].Sample.Point).Length > 2 * settings.Link)
                            keep.Add(node);
                    keep.Add(arc[^1]);
                    arc = keep.ToArray();
                    var delta = trace[^1].First.OffsetFrom(trace[0].First);
                    if (Math.Abs(delta.X / firstDomain.Width) >= Math.Abs(delta.Y / firstDomain.Height) ? delta.X < 0 : delta.Y < 0)
                        Array.Reverse(arc);
                    arcs.Add(arc);
                    return true;
                }
                var sense = 0d;
                for (var offset = 0; offset < arc.Length && sense == 0; offset++)
                {
                    var sample = arc[(arc.Length / 2 + offset) % arc.Length].Sample;
                    if (TryReadTraceJet(first, sample.FirstParameters, allowContinuation: false, out var left) &&
                        TryReadTraceJet(second, sample.SecondParameters, allowContinuation: false, out var right))
                        sense = left.Normal.Cross(right.Normal).Dot(chord);
                }
                if (sense == 0 || !double.IsFinite(sense))
                {
                    state?.Fail(SplinePatchSearchFailureKind.UnresolvedCell, witness.Point);
                    return false;
                }
                if (sense < 0)
                    Array.Reverse(arc);
                arcs.Add(arc);
                return true;
            }

            SurfaceIntersectionSample Witness(SectionUvPair site)
            {
                var uv = firstDomain.Clamp(site.First);
                var st = secondDomain.Clamp(site.Second);
                var left = a.EvaluateIntersectionSource(uv);
                var right = b.EvaluateIntersectionSource(st);
                return new(left.Along(right.OffsetFrom(left), .5), uv, st);
            }

            static BezierSectionPatch[] ReadCells(PreparedSplineIntersectionPatch patch)
            {
                var cells = patch.Pieces.Span;
                var result = new BezierSectionPatch[cells.Length];
                for (var i = 0; i < cells.Length; i++)
                {
                    var surface = cells[i].Surface;
                    result[i] = new(surface.Reparameterize(UnitSquare), surface.ActiveSurfaceBounds, cells[i].ControlProof);
                }
                return result;
            }
        }

        private bool SearchRegularCells(BezierSectionPatch a, BezierSectionPatch b, double resolution, double pad, double localReach,
            int depth, SplinePatchSearchState? state, CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (state is null ? ++_visitedPairs > 100_000 : !state.TryVisitCell())
            {
                state?.Fail(SplinePatchSearchFailureKind.CellPairBudgetExceeded, a.Surface.Evaluate(.5, .5));
                return false;
            }
            var cellA = a.Piece;
            var cellB = b.Piece;
            var relation = cellA.ClassifyIntersectionWith(cellB, pad);
            if (relation == SplineIntersectionCellRelation.Separated)
                return true;
            if (depth == 0 && relation == SplineIntersectionCellRelation.Unresolved)
                _stationarySeedPairs.Add(new(a.Domain, b.Domain));
            var sizeA = a.Hull.Size.Length;
            var sizeB = b.Hull.Size.Length;
            var extent = Math.Max(sizeA, sizeB);
            var world = Math.Max(a.Hull.MaximumMagnitude, b.Hull.MaximumMagnitude);
            var roundoff = Math.Min(tolerance / 128, Math.Max(32 * (Math.BitIncrement(1d) - 1) * world, extent * 1e-14));
            var boundaryFailed = false;
            if (relation == SplineIntersectionCellRelation.Transverse && roundoff > 0 &&
                RegularSlice.Create(ReadDerivativeRanges(a, b)) is { } slice)
            {
                if (TraceCell(a, b, slice, roundoff, cancellationToken))
                {
                    if (state is not null)
                        state.TracedRegularCells++;
                    return true;
                }
                boundaryFailed = true;
            }
            if (extent <= localReach && roundoff > 0 && TryResolveLocalSeparation(a, b, resolution, roundoff, cancellationToken))
                return true;
            if (depth >= 72 || !(extent > resolution))
            {
                state?.Fail(boundaryFailed ? SplinePatchSearchFailureKind.BoundarySolveFailed :
                    SplinePatchSearchFailureKind.UnresolvedCell, a.Surface.Evaluate(.5, .5));
                return false;
            }

            var splitFirst = sizeA >= sizeB;
            var cell = splitFirst ? cellA : cellB;
            var alongU = cell.GetControlPolygonLength(SurfaceParameterAxis.U) >= cell.GetControlPolygonLength(SurfaceParameterAxis.V);
            var (low, high) = (splitFirst ? a : b).Split(alongU);
            return splitFirst
                ? SearchRegularCells(low, b, resolution, pad, localReach, depth + 1, state, cancellationToken) &&
                  SearchRegularCells(high, b, resolution, pad, localReach, depth + 1, state, cancellationToken)
                : SearchRegularCells(a, low, resolution, pad, localReach, depth + 1, state, cancellationToken) &&
                  SearchRegularCells(a, high, resolution, pad, localReach, depth + 1, state, cancellationToken);
        }
    }
}
