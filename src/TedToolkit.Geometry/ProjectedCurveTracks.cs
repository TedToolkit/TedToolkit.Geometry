// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts projected track crossings and cut deduplication in solidcore/src/hlr.rs.

using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>A bounded spatial curve whose source parameters identify projected portions.</summary>
/// <param name="Curve">The spatial curve.</param>
/// <param name="Interval">The finite positive interval to project.</param>
public readonly record struct ProjectedCurveTrack(ICurve3d Curve, ParameterInterval Interval);

/// <summary>Partitions spatial tracks at contacts in an orthographic projection.</summary>
public static class ProjectedCurveTracks
{
    /// <summary>Finds the sorted source parameters at which projected tracks meet.</summary>
    /// <param name="tracks">The bounded curves, in result order.</param>
    /// <param name="frame">The finite orthonormal frame defining the projection plane.</param>
    /// <param name="tolerance">The finite nonnegative positional tolerance, in projection-plane units.</param>
    /// <param name="cancellationToken">Cancels preparation or contact search between curve pairs.</param>
    /// <returns>One array of cuts per track, including its two interval endpoints.</returns>
    /// <remarks>Crossings, tangencies, nonadjacent self-intersections and ends of overlapping runs contribute cuts.
    /// Tracks whose projections collapse to a point retain their two endpoints.</remarks>
    /// <exception cref="ArgumentException">A track has no curve or the frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A track interval or the tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve has no exact spline representation with a source parameter mapping.</exception>
    /// <exception cref="ArithmeticException">A projected bound or contact exceeds the available numerical range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static ImmutableArray<ImmutableArray<double>> FindCuts(ReadOnlySpan<ProjectedCurveTrack> tracks, Frame3d frame,
        double tolerance = 1e-8, CancellationToken cancellationToken = default) =>
        FindCuts(tracks, tracks.Length, frame, tolerance, cancellationToken);

    internal static ImmutableArray<ImmutableArray<double>> FindCuts(ReadOnlySpan<ProjectedCurveTrack> tracks, int requestedCount,
        Frame3d frame, double tolerance, CancellationToken cancellationToken, OrthographicWorkers workers = default, bool[]? needed = null,
        Func<int, int, bool>? isIncidentSilhouette = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The projection frame must be finite and orthonormal.", nameof(frame));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var prepared = workers.Map<ProjectedCurveTrack, PreparedTrack>(tracks, 16,
            (i, track, _) => new(track, frame, i < requestedCount && needed?[i] != false) { Index = i }, cancellationToken);

        var projection = PlaneProjection3d.Parallel(frame.Origin, frame.ZAxis);
        var search = prepared.Where(track => track.Bounds.MaximumLength > 0).OrderBy(track => track.Bounds.Min.X).ToArray();
        workers.For(search.Length, 16, (i, token) =>
        {
            var first = search[i];
            if (first.Requested && first.MayCrossItself)
                AddCuts(first, first, first.Spline.IntersectProjectedSelf(projection, tolerance));
            for (var j = i + 1; j < search.Length; j++)
            {
                token.ThrowIfCancellationRequested();
                var second = search[j];
                if (second.Bounds.Min.X - first.Bounds.Max.X > tolerance)
                    break;
                if (!first.Requested && !second.Requested)
                    continue;
                if (first.Bounds.Min.Y - second.Bounds.Max.Y > tolerance || second.Bounds.Min.Y - first.Bounds.Max.Y > tolerance)
                    continue;
                // Extract may keep a clamped spline instance. Distinct tracks can share that original curve.
                var other = ReferenceEquals(first.Spline, second.Spline)
                    ? BSplineCurve.FromControlNet(second.Spline.Degree, second.Spline.ControlPoints, second.Spline.Knots, second.Spline.Weights)
                    : second.Spline;
                var hits = first.Spline.IntersectProjectedCurve(other, projection, tolerance);
                if (isIncidentSilhouette is not null && hits.Overlaps.Length > 0)
                {
                    if (isIncidentSilhouette(first.Index, second.Index))
                        hits = RefineSilhouetteContact(first.Spline, other, projection, hits, firstIsSilhouette: true);
                    else if (isIncidentSilhouette(second.Index, first.Index))
                        hits = RefineSilhouetteContact(first.Spline, other, projection, hits, firstIsSilhouette: false);
                }
                AddCuts(first, second, hits);
            }
        }, cancellationToken);
        var cuts = workers.Map(requestedCount, 16, (i, _) => prepared[i].Requested ? prepared[i].GetCuts(tolerance) : ImmutableArray<double>.Empty, cancellationToken);
        return ImmutableCollectionsMarshal.AsImmutableArray(cuts);
    }

    // hlr.rs::refine and contact_splits. At a silhouette tip the projected tracks
    // can stay within scene tolerance all the way to a nearby spline knot. A false
    // overlap end there gives the classifier a short interval inside its own-ray margin.
    private static ProjectedCurveIntersections RefineSilhouetteContact(BSplineCurve first, BSplineCurve second,
        PlaneProjection3d projection, ProjectedCurveIntersections hits, bool firstIsSilhouette)
    {
        var side = firstIsSilhouette ? first : second;
        if (!hits.Overlaps.Any(MeetsTip))
            return hits;

        // Resolve this pair down to rounding. Require a spatial tangent at the actual
        // end of the generator, and preserve all other crossing and overlap witnesses.
        var strict = first.IntersectProjectedCurve(second, projection, tolerance: 0);
        var retained = hits.Overlaps.Where(run => !IsTipRun(run)).ToArray();
        if (retained.Length == hits.Overlaps.Length)
            return hits;
        return new([.. hits.Points, .. strict.Points], [.. retained, .. strict.Overlaps]);

        bool MeetsTip(ProjectedCurveOverlap run)
        {
            var interval = firstIsSilhouette ? run.FirstParameters : run.SecondParameters;
            return run.Kind == ProjectedCurveOverlapKind.Curved && run.ProjectedGap > 0 &&
                (interval.Min == side.DomainStart || interval.Max == side.DomainEnd);
        }

        bool IsTipRun(ProjectedCurveOverlap run)
        {
            if (!MeetsTip(run))
                return false;
            foreach (var hit in strict.Points)
            {
                var point = hit.Witness;
                var tip = firstIsSilhouette ? point.FirstParameter : point.SecondParameter;
                if (tip != side.DomainStart && tip != side.DomainEnd ||
                    hit.Contact.Kind != CurveIntersectionContactKind.Tangent || hit.Contact.IsTolerant ||
                    !run.FirstParameters.Contains(point.FirstParameter) || !run.SecondParameters.Contains(point.SecondParameter))
                    continue;
                var scale = Math.Max(point.FirstPoint.MaximumMagnitude, point.SecondPoint.MaximumMagnitude);
                if (point.FirstPoint.OffsetFrom(point.SecondPoint).Length <= CertifiedGeometry.Gamma(128) * (1 + scale))
                    return true;
            }
            return false;
        }
    }

    private static void AddCuts(PreparedTrack first, PreparedTrack second, ProjectedCurveIntersections contacts)
    {
        foreach (var point in contacts.Points)
        {
            var witness = point.Witness;
            if (first.Requested)
                first.AddCut(first.SourceParameter(witness.FirstParameter, witness.FirstPoint));
            if (second.Requested)
                second.AddCut(second.SourceParameter(witness.SecondParameter, witness.SecondPoint));
        }

        var runs = new List<(double StartFirst, double EndFirst, double StartSecond, double EndSecond)>();
        foreach (var overlap in contacts.Overlaps)
        {
            if (overlap.Kind == ProjectedCurveOverlapKind.CollapsedPoint)
                continue;
            var a = overlap.Start;
            var b = overlap.End;
            runs.Add((first.SourceParameter(a.FirstParameter, a.FirstPoint), first.SourceParameter(b.FirstParameter, b.FirstPoint),
                second.SourceParameter(a.SecondParameter, a.SecondPoint), second.SourceParameter(b.SecondParameter, b.SecondPoint)));
        }
        runs.Sort(static (a, b) => a.StartFirst.CompareTo(b.StartFirst));
        for (var i = 0; i < runs.Count; i++)
        {
            var run = runs[i];
            while (i + 1 < runs.Count)
            {
                var next = runs[i + 1];
                if (Math.Abs(next.StartFirst - run.EndFirst) > first.ParameterResolution ||
                    Math.Abs(next.StartSecond - run.EndSecond) > second.ParameterResolution ||
                    Math.Sign(run.EndSecond - run.StartSecond) != Math.Sign(next.EndSecond - next.StartSecond))
                    break;
                run = (run.StartFirst, next.EndFirst, run.StartSecond, next.EndSecond);
                i++;
            }
            if (first.Requested)
            {
                first.AddCut(run.StartFirst);
                first.AddCut(run.EndFirst);
            }
            if (second.Requested)
            {
                second.AddCut(run.StartSecond);
                second.AddCut(run.EndSecond);
            }
        }
    }

    internal sealed class PreparedTrack
    {
        private readonly ProjectedCurveTrack _source;
        private readonly bool _keepsParameters;
        private readonly AngularSource? _angular;

        internal PreparedTrack(ProjectedCurveTrack source, Frame3d frame, bool requested)
        {
            var curve = source.Curve ?? throw new ArgumentException("A projected track must have a curve.", "tracks");
            var interval = source.Interval;
            if (!(interval.Length > 0 && double.IsFinite(interval.Length) && curve.DomainStart <= interval.Min &&
                interval.Max <= curve.DomainEnd))
                throw new ArgumentOutOfRangeException("tracks", "Each track requires a finite positive interval within its source curve.");
            var form = ExactCurveSplineForm.Read(curve, interval)
                ?? throw new NotSupportedException("A projected track has no exact spline form.");
            _source = source;
            Requested = requested;
            _keepsParameters = form.KeepsSourceParameters;
            _angular = ReadAngularSource(curve);
            if (!_keepsParameters && !_angular.HasValue && curve is not Hyperbola3d)
                throw new NotSupportedException("The projected spline has no mapping to its source parameters.");
            Spline = form.Spline.Extract(form.Domain);
            var bounds = Bounds2d.Empty;
            foreach (var control in Spline.ControlPoints)
            {
                var point = frame.ToLocal(control);
                if (!(double.IsFinite(point.X) && double.IsFinite(point.Y)))
                    throw new ArithmeticException("A projected track bound exceeds double precision.");
                bounds = bounds.Include(new(point.X, point.Y));
            }
            Bounds = bounds;
            if (Requested && _keepsParameters)
                foreach (var knot in Spline.Knots)
                    if (knot > interval.Min && knot < interval.Max && Spline.HasPointQueryBreak(knot))
                        Cuts.Add(knot);
        }

        internal int Index { get; init; }
        internal Bounds2d Bounds { get; }
        internal bool Requested { get; }
        internal BSplineCurve Spline { get; }
        internal bool MayCrossItself => !_angular.HasValue && _source.Curve is not Hyperbola3d &&
            (Spline.Degree > 1 || Spline.ControlPoints.Length > 2);
        internal double ParameterResolution => 1e-10 * _source.Interval.Length;
        private List<double> Cuts { get; } = [];

        internal void AddCut(double parameter)
        {
            lock (Cuts)
                Cuts.Add(parameter);
        }

        internal double SourceParameter(double parameter, Point3d point)
        {
            var interval = _source.Interval;
            if (_keepsParameters)
                return interval.Clamp(parameter);
            if (parameter == Spline.DomainStart)
                return interval.Min;
            if (parameter == Spline.DomainEnd)
                return interval.Max;
            if (_angular is { } angular)
            {
                var fraction = (parameter - Spline.DomainStart) / (Spline.DomainEnd - Spline.DomainStart);
                var guess = double.Lerp(interval.Min, interval.Max, fraction);
                var local = angular.Frame.ToLocal(point);
                var angle = Math.Atan2(local.Y / angular.RadiusY, local.X / angular.RadiusX);
                var turn = Math.Round((angular.Start + angular.Sweep * guess - angle) / Math.Tau);
                return interval.Clamp((angle + turn * Math.Tau - angular.Start) / angular.Sweep);
            }
            return interval.Clamp(((Hyperbola3d)_source.Curve).GetParameterCandidate(point));
        }

        internal ImmutableArray<double> GetCuts(double tolerance)
        {
            var interval = _source.Interval;
            var sorted = ImmutableArray.CreateBuilder<double>();
            sorted.Add(interval.Min);
            Cuts.Sort();
            foreach (var cut in Cuts)
                if (cut > interval.Min && cut < interval.Max && !SameLocation(cut, sorted[^1]) && !SameLocation(cut, interval.Max))
                    sorted.Add(cut);
            sorted.Add(interval.Max);
            return sorted.ToImmutable();

            bool SameLocation(double a, double b) => a == b || Math.Abs(a - b) <= ParameterResolution &&
                _source.Curve.Evaluate(a).OffsetFrom(_source.Curve.Evaluate(b)).Length <= tolerance;
        }

        private static AngularSource? ReadAngularSource(ICurve3d curve) => curve switch
        {
            Circle3d circle => new(circle.Frame, circle.Radius, circle.Radius, 0, 1),
            CircularArc3d arc => new(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, 0, 1),
            Ellipse3d ellipse => new(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, 0, 1),
            EllipticalArc3d arc => new(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius, arc.StartAngleRadians, arc.SweepRadians),
            _ => null,
        };

        private readonly record struct AngularSource(Frame3d Frame, double RadiusX, double RadiusY, double Start, double Sweep);
    }
}
