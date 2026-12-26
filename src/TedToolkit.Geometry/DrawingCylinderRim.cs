// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-hlr/src/hlr.rs::{contact_splits,nearest_param}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

// A silhouette can touch an edge without crossing its projection. On a cylinder
// the two trimmed generators end exactly where the rim changes facing. Keep the
// spatial witnesses until all edges of this placement have been collected.
internal sealed class OrthographicSilhouetteContacts
{
    private readonly Dictionary<(int Body, BrepFaceId Face), List<Point3d>> _ends = [];

    private readonly Dictionary<int, OrthographicOcclusionTrack> _owned = [];

    internal void Register(int index, OrthographicOcclusionTrack track)
    {
        if (track.Body is not { } body || track.IncidentFaces.IsDefaultOrEmpty)
            return;
        _owned.Add(index, track);
        if (track.IsSilhouette)
            Add(body, track.Source, track.IncidentFaces);
    }

    internal bool IsIncidentSilhouette(int silhouette, int edge) =>
        _owned.TryGetValue(silhouette, out var side) && side.IsSilhouette &&
        _owned.TryGetValue(edge, out var rim) && !rim.IsSilhouette && rim.Body == side.Body &&
        side.IncidentFaces.Any(face => rim.IncidentFaces.Contains(face));

    internal void Add(int body, ProjectedCurveTrack silhouette, ImmutableArray<BrepFaceId> faces)
    {
        var first = silhouette.Curve.Evaluate(silhouette.Interval.Min);
        var last = silhouette.Curve.Evaluate(silhouette.Interval.Max, SplineKnotSide.Left);
        foreach (var face in faces)
        {
            if (!_ends.TryGetValue((body, face), out var points))
                _ends.Add((body, face), points = []);
            points.Add(first);
            if (last != first)
                points.Add(last);
        }
    }

    internal ImmutableArray<double> Split(OrthographicOcclusionTrack edge, ImmutableArray<double> cuts,
        double size, CancellationToken cancellationToken)
    {
        if (_ends.Count == 0 || edge.IsSilhouette || edge.Body is not { } body || edge.IncidentFaces.IsDefaultOrEmpty)
            return cuts;

        var range = edge.Source.Interval;
        var curve = edge.Source.Curve;
        var tolerance = 1e-7 + 1e-9 * size;
        var margin = 1e-12 * range.Length;
        Bounds3d? bounds = null;
        SortedSet<double>? result = null;
        foreach (var face in edge.IncidentFaces)
        {
            if (!_ends.TryGetValue((body, face), out var points))
                continue;
            // The clipped spline hull is a conservative spatial alternative to
            // the kernel's screen box padded by sample sag. A missing box never culls.
            if (bounds is null && curve is BSplineCurve spline && spline.TryGetCertifiedPieceBounds(range, out var hull))
                bounds = hull;
            foreach (var point in points)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (bounds is { } box && !box.Contains(point, tolerance))
                    continue;
                var t = Nearest(edge.Source, point);
                if (t > range.Min + margin && t < range.Max - margin &&
                    curve.Evaluate(t).OffsetFrom(point).Length <= tolerance)
                    (result ??= new(cuts)).Add(t);
            }
        }
        if (result is null)
            return cuts;

        // A simultaneous projected intersection may already have cut here.
        // Proximity in parameter alone is insufficient on a short knot span.
        var sorted = ImmutableArray.CreateBuilder<double>(result.Count);
        foreach (var t in result)
        {
            if (sorted.Count == 0 || t - sorted[^1] > 1e-10 * range.Length ||
                curve.Evaluate(t).OffsetFrom(curve.Evaluate(sorted[^1])).Length > 1e-9 * Math.Max(1, size))
                sorted.Add(t);
        }
        return sorted.ToImmutable();
    }

    private static double Nearest(ProjectedCurveTrack edge, Point3d end)
    {
        const int steps = 64;
        var curve = edge.Curve;
        var domain = edge.Interval;
        var best = 0;
        var least = double.PositiveInfinity;
        for (var i = 0; i <= steps; i++)
        {
            var gap = Distance(At(i));
            if (gap < least)
                (best, least) = (i, gap);
        }

        var low = At(Math.Max(0, best - 1));
        var high = At(Math.Min(steps, best + 1));
        var ratio = .5 * (Math.Sqrt(5) - 1);
        for (var i = 0; i < 80; i++)
        {
            var a = high - ratio * (high - low);
            var b = low + ratio * (high - low);
            if (Distance(a) <= Distance(b))
                high = b;
            else
                low = a;
        }
        return .5 * (low + high);

        double At(int i) => i == steps ? domain.Max : domain.Min + domain.Length * (i / (double)steps);
        double Distance(double parameter) => curve.Evaluate(parameter).OffsetFrom(end).Length;
    }
}
