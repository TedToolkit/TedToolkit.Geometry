// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts support certification, edge ownership and clipping in ssi/src/coincide.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static bool TryTraceCoincidentPair(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        SplineIntersectionEquation firstEquation, SplineIntersectionEquation secondEquation,
        double tolerance, SplinePatchSearchState? state, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SplineTraceIntersection? intersection)
    {
        intersection = null;
        var a = first.Surface.GetControlNetBounds();
        var b = second.Surface.GetControlNetBounds();
        var settings = ReadSplineTraceSettings(a, b, tolerance);
        if (!settings.IsValid || !a.Expand(settings.Padding).TryIntersect(b, out _))
            return false;
        if (!OnSupport(first, secondEquation) && !OnSupport(second, firstEquation))
            return false;
        return new CoincidentSplineBoundary(first, second, settings, tolerance, cancellationToken).TryBuild(state, out intersection);

        bool OnSupport(PreparedSplineIntersectionPatch patch, SplineIntersectionEquation equation)
        {
            if (equation.Degree == 0)
                return false;
            foreach (var piece in patch.Pieces.Span)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var cell = piece.Surface;
                var uv = cell.ActiveSurfaceBounds;
                var gap = Math.Min(tolerance / 4, 1e-6 * cell.GetControlNetBounds().Size.Length);
                if (!OnSurface(cell.Evaluate(uv.Min.X, uv.Min.Y)) || !OnSurface(cell.Evaluate(uv.Max.X, uv.Min.Y)) ||
                    !OnSurface(cell.Evaluate(uv.Min.X, uv.Max.Y)) || !OnSurface(cell.Evaluate(uv.Max.X, uv.Max.Y)) ||
                    !OnSurface(cell.Evaluate(uv.Midpoint.X, uv.Midpoint.Y)) ||
                    !equation.TryCompose(piece, out var field) || field.Relation != SplineImplicitFieldRelation.OnSurface)
                    return false;

                bool OnSurface(Point3d point) => equation.TryProject(point, out var foot) &&
                    foot.OffsetFrom(point).Length <= gap;
            }
            return true;
        }
    }

    private sealed class CoincidentSplineBoundary(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        SplineTraceSettings settings, double tolerance, CancellationToken cancellationToken)
    {
        private readonly double _domainSlack = Math.Min(1e-9, tolerance / (16 * settings.Size));

        internal bool TryBuild(SplinePatchSearchState? state, [NotNullWhen(true)] out SplineTraceIntersection? intersection)
        {
            intersection = null;
            var mayJoin = (first.ClosedDirections | second.ClosedDirections) == SurfaceSeamDirections.None;
            for (var refinement = 0; refinement < 4; refinement++)
            {
                var arcs = new List<ReadOnlyMemory<SurfaceIntersectionTracePoint>>();
                var sampleSize = Math.ScaleB(settings.Size, -2 * refinement);
                ReadEdges(first, second, swapped: false, sampleSize, arcs);
                ReadEdges(second, first, swapped: true, sampleSize, arcs);
                if (state is not null)
                    state.ArcsBeforeAssembly += arcs.Count;
                // Keep both UV copies of a periodic seam. Refinement also keeps each edge's exact corner approach.
                var traces = mayJoin && refinement == 0
                    ? JoinSplineIntersectionArcs(arcs, [], settings.Link, settings.Resolution, cancellationToken)
                    : arcs.ConvertAll(static arc => new SurfaceIntersectionTrace(arc.ToArray(), false)).ToArray();
                if (!TryFitJoinedSplineTraces(first, second, traces, tolerance, cancellationToken, out var fits))
                {
                    state?.Fail(SplinePatchSearchFailureKind.FitFailed, traces[0].Points.Span[0].Sample.Point);
                    continue;
                }
                for (var i = 0; i < fits.Length; i++)
                    fits[i] = fits[i] with { IsCoincidentBoundary = true };
                intersection = new(fits, [], []);
                return true;
            }
            return false;
        }

        private void ReadEdges(PreparedSplineIntersectionPatch owner, PreparedSplineIntersectionPatch other, bool swapped,
            double sampleSize, List<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs)
        {
            var box = owner.Surface.ActiveSurfaceBounds;
            var otherBox = other.Surface.ActiveSurfaceBounds;
            var otherIsAffine = AffineSurfaceChart.TryCreate(other.Surface, out var otherChart)
                && otherChart.Resolution <= tolerance / 4;
            var bothAffine = otherIsAffine && AffineSurfaceChart.TryCreate(owner.Surface, out var ownerChart)
                && ownerChart.Resolution <= tolerance / 4;
            Point2d[] corners = [box.Min, new(box.Max.X, box.Min.Y), box.Max, new(box.Min.X, box.Max.Y)];
            for (var i = 0; i < corners.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var from = corners[i];
                var delta = corners[(i + 1) % corners.Length].OffsetFrom(from);
                FieldPoint Read(double t)
                {
                    var uv = box.Clamp(from.Along(delta, t));
                    return new(owner.Surface.Evaluate(uv.X, uv.Y), uv);
                }

                var a = Read(0);
                var b = Read(1);
                var mid = Read(.5);
                if (Math.Max(b.Point.OffsetFrom(a.Point).Length, mid.Point.OffsetFrom(a.Point).Length) <= 1e-12)
                    continue;
                if (bothAffine)
                {
                    var start = otherChart.ParametersOf(a.Point);
                    var step = otherChart.ParametersOf(b.Point).OffsetFrom(start);
                    var lo = 0d;
                    var hi = 1d;
                    if (!ClipAffineEdge(otherBox.U, start.X, step.X, ref lo, ref hi) ||
                        !ClipAffineEdge(otherBox.V, start.Y, step.Y, ref lo, ref hi) || hi <= lo ||
                        swapped && DomainMargin(otherBox, start.Along(step, double.Lerp(lo, hi, .5))) <= _domainSlack)
                        continue;
                    var run = new List<SurfaceIntersectionTracePoint>(2);
                    foreach (var t in new[] { lo, hi })
                        if (Locate(Read(t), null).Sample is { } sample)
                            run.Add(new(sample, 0, 0));
                    Finish(run, swapped, arcs);
                    continue;
                }

                var nodes = SampleIntersectionSection(Read, sampleSize, cancellationToken);
                Point2d? hint = null;
                if (other.ClosedDirections != SurfaceSeamDirections.None)
                {
                    // Start on the seam representative approached by the interior of this edge and chart.
                    var seed = Read(1e-6).Parameters;
                    seed = seed.Along(box.Midpoint.OffsetFrom(seed), 1e-8);
                    hint = PairedUv(Locate(new(owner.Surface.Evaluate(seed.X, seed.Y), seed), null).Sample);
                }
                ClipSampledEdge(Read, nodes, Locate, hint, swapped, arcs);
            }

            LocatedEdgePoint Locate(FieldPoint site, Point2d? hint)
            {
                Point2d? uv;
                double margin;
                if (otherIsAffine)
                {
                    uv = otherChart.ParametersOf(site.Point);
                    margin = DomainMargin(otherBox, uv.Value);
                }
                else if (!TryLocateRadialChart(other, site.Point, hint, settings.Size, tolerance / 4, _domainSlack,
                    out uv, out margin))
                {
                    uv = other.TryPlacePoint(site.Point, out var recovered, hint) ? recovered : null;
                    margin = uv is { } placed ? DomainMargin(otherBox, placed) : double.NegativeInfinity;
                }
                if (uv is not { } unbounded || margin < -_domainSlack)
                    return new(null, margin);
                var bounded = otherBox.Clamp(unbounded);
                if (other.Surface.Evaluate(bounded.X, bounded.Y).OffsetFrom(site.Point).Length > tolerance / 4)
                    return new(null, margin);
                return new(swapped ? new(site.Point, bounded, site.Parameters) : new(site.Point, site.Parameters, bounded), margin);
            }

            Point2d? PairedUv(SurfaceIntersectionSample? sample) => swapped ? sample?.FirstParameters : sample?.SecondParameters;
        }

        private static bool ClipAffineEdge(ParameterInterval range, double start, double step, ref double lo, ref double hi)
        {
            var roundoff = 32 * 2.220446049250313e-16 * range.Length;
            if (Math.Abs(step) <= roundoff && Math.Abs(range.Clamp(start) - start) <= roundoff)
                return true;
            return ClipSegmentAxis(range, start, step, ref lo, ref hi);
        }

        private void ClipSampledEdge(Func<double, FieldPoint> read, List<(double T, FieldPoint Point)> nodes,
            Func<FieldPoint, Point2d?, LocatedEdgePoint> locate, Point2d? hint, bool swapped,
            List<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs)
        {
            var shrink = swapped ? _domainSlack : -_domainSlack;
            var run = new List<SurfaceIntersectionTracePoint>();
            var before = locate(nodes[0].Point, hint);
            var start = nodes[0].T;
            if (IsInside(before))
                Add(before.Sample!.Value);
            for (var i = 1; i < nodes.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (end, point) = nodes[i];
                var after = locate(point, hint);
                if (IsInside(before) != IsInside(after))
                {
                    var boundary = FindCrossing(start, end, before, after);
                    Add(boundary);
                    if (IsInside(before))
                        Finish(run, swapped, arcs);
                }
                if (IsInside(after))
                    Add(after.Sample!.Value);
                (start, before) = (end, after);
            }
            Finish(run, swapped, arcs);

            bool IsInside(LocatedEdgePoint at) => at.Sample is not null && at.Margin >= shrink;

            void Add(SurfaceIntersectionSample sample)
            {
                hint = swapped ? sample.FirstParameters : sample.SecondParameters;
                if (run.Count == 0 || run[^1].Sample.Point.OffsetFrom(sample.Point).Length > settings.Link * 1e-4)
                    run.Add(new(sample, 0, 0));
            }

            SurfaceIntersectionSample FindCrossing(double lo, double hi, LocatedEdgePoint a, LocatedEdgePoint b)
            {
                var insideA = IsInside(a);
                var inside = (insideA ? a : b).Sample!.Value;
                var seed = swapped ? inside.FirstParameters : inside.SecondParameters;
                var exact = (a.Margin >= 0) != (b.Margin >= 0);
                var side = exact ? a.Margin >= 0 : insideA;
                for (var n = 0; n < 60; n++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var mid = double.Lerp(lo, hi, .5);
                    if (mid <= lo || mid >= hi)
                        break;
                    var candidate = locate(read(mid), seed);
                    var isIn = exact ? candidate.Margin >= 0 && candidate.Sample is not null : IsInside(candidate);
                    if (isIn)
                        inside = candidate.Sample!.Value;
                    if (side == isIn)
                        lo = mid;
                    else
                        hi = mid;
                }
                return inside;
            }
        }

        private void Finish(List<SurfaceIntersectionTracePoint> run, bool swapped,
            List<ReadOnlyMemory<SurfaceIntersectionTracePoint>> arcs)
        {
            if (run.Count > 1)
            {
                var sample = run[run.Count / 2].Sample;
                if (swapped && TryReadTraceJet(first.Surface, sample.FirstParameters, allowContinuation: false, out var a) &&
                    TryReadTraceJet(second.Surface, sample.SecondParameters, allowContinuation: false, out var b) &&
                    a.Normal.Dot(b.Normal) < 0)
                    run.Reverse();
                arcs.Add(run.ToArray());
            }
            run.Clear();
        }

        private readonly record struct LocatedEdgePoint(SurfaceIntersectionSample? Sample, double Margin);
    }
}
