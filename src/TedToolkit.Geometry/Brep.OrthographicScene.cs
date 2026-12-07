// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam and tangent edge classification in solidcore/src/hlr.rs::prepare_cancellable.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal void AddSceneEdgeTracks(int placement, bool omitTangent, int maximumTracks, List<OrthographicOcclusionTrack> tracks,
        List<OrthographicSceneSource> sources, CancellationToken cancellationToken)
    {
        var occurrenceTable = WalkEdgeUses();
        var supports = new SceneSupport?[_faces.Length];
        var size = GetBounds(modelTolerance: 0).Size.Length;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (!(edge.Interval.Length > 0))
                continue;
            var occurrences = occurrenceTable[i];
            var distinct = occurrences?.DistinctBy(use => use.Face).ToArray() ?? [];
            if (distinct.Length == 1 && occurrences!.Count > 1)
                continue;
            var tangent = false;
            if (distinct is [var first, var second])
            {
                if (GetSupport(first.Face).AgreesWith(GetSupport(second.Face), size))
                    continue;
                tangent = IsSceneTangent(edge, first, second);
                if (omitTangent && tangent)
                    continue;
            }
            if (tracks.Count >= maximumTracks)
                throw new OrthographicSceneLimitException(OrthographicSceneLimit.Tracks, maximumTracks);
            var curve = edge.Curve;
            var deviation = 0d;
            if (ExactCurveSplineForm.Read(curve, edge.Interval) is null)
            {
                var tolerance = Math.Max(1e-9 * (1 + size), Tolerance / 8);
                var fit = curve.ApproximateAsSpline(tolerance, [edge.Interval.Min, edge.Interval.Max],
                    new(MatchParameterization: true, SplineRetention: SplineApproximationRetention.ReuseSource));
                if (fit.Curve is not BSplineCurve spline || fit.MaximumSampledDeviation > tolerance)
                    throw new NotSupportedException($"Scene edge {i} has no bounded source spline at the requested tolerance.");
                curve = spline.Reparameterize(edge.Interval);
                deviation = fit.MaximumSampledDeviation;
            }
            tracks.Add(new(new(curve, edge.Interval), placement, [.. distinct.Select(use => use.Face)]) { SampledDeviation = deviation });
            sources.Add(new OrthographicSceneSource.Edge(new(i), tangent));
        }

        SceneSupport GetSupport(BrepFaceId id)
        {
            if (supports[id.Index] is { } cached)
                return cached;
            var face = GetFace(id);
            var result = face.Surface.IsPlanar(out var plane, out _) ? new SceneSupport(plane, null) :
                new SceneSupport(null, ReadSilhouetteAxis(ReadAnalyticFootSupport(face)?.Surface ??
                    face.Surface.RecognizeAnalyticSupport(torusClearance: 0)));
            supports[id.Index] = result;
            return result;
        }
    }

    private bool IsSceneTangent(BrepEdge edge, BrepEdgeUseReference first, BrepEdgeUseReference second)
    {
        var a = GetFace(first.Face);
        var b = GetFace(second.Face);
        var trimA = GetLoop(a.Loops[first.LoopIndex]).GetTrim(first.TrimIndex);
        var trimB = GetLoop(b.Loops[second.LoopIndex]).GetTrim(second.TrimIndex);
        try
        {
            for (var i = 1; i <= 3; i++)
            {
                var t = double.Lerp(edge.Interval.Min, edge.Interval.Max, i / 4d);
                if (!TryReadEdgeUseFaceFrame(a, false, trimA.ParameterCurve, edge, t, out var fa) ||
                    !TryReadEdgeUseFaceFrame(b, false, trimB.ParameterCurve, edge, t, out var fb) ||
                    fa.Normal.Direction.Cross(fb.Normal.Direction).Length >= 1e-6)
                    return false;
            }
        }
        catch (Exception ex) when (ex is ArithmeticException or NotSupportedException)
        {
            return false;
        }
        return true;
    }

    private readonly record struct SceneSupport(Plane3d? Plane, SilhouetteAxis? Shape)
    {
        internal bool AgreesWith(SceneSupport other, double size)
        {
            const double tolerance = 1e-9;
            if (Plane is { } first && other.Plane is { } second)
                return first.Normal.Cross(second.Normal).Length <= tolerance &&
                    Math.Abs(second.Origin.OffsetFrom(first.Origin).Dot(first.Normal)) <= tolerance * (1 + size);
            return Shape is { } a && other.Shape is { } b && a.AgreesWith(b, size, tolerance);
        }
    }
}
