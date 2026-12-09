// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent closed tubes in solidcore-ops/src/sweep.rs::curve_swept.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private readonly record struct ClosedNestedSweepSection(BSplineCurve[] Splines, Range Outer, Range Hole);

    private static ClosedNestedSweepSection? ReadClosedNestedSweepSection(ReadOnlySpan<ICurve3d> profile,
        ReadOnlySpan<ICurve3d> path, ReadOnlySpan<SweepPathSegment> segments, double modelTolerance, double proofTolerance)
    {
        // Avoid changing section handling for arbitrary supported sweep curves. The half-space proof below uses the authored lines.
        foreach (var curve in profile)
            if (curve is not LineSegment3d { Start.IsFinite: true, End.IsFinite: true })
                return null;

        try
        {
            var runs = SweepPathQueries.GetClosedLoopRuns(profile, proofTolerance);
            if (runs.Length != 2 || !CurvePlanarity.TryGetPlane(profile, proofTolerance, out var planar))
                return null;
            var first = profile[runs[0]];
            var second = profile[runs[1]];
            if (ReadClosedSweepSection(first, path, segments, modelTolerance, proofTolerance) is not { } firstSplines ||
                ReadClosedSweepSection(second, path, segments, modelTolerance, proofTolerance) is not { } secondSplines)
                return null;

            var normal = new RoundedVector3d(planar.Plane.Normal);
            var clearance = Math.Max(modelTolerance, Brep.DefaultTolerance);
            if (ProvesNestedSweepProfile(first, second, normal, clearance))
                return new([.. firstSplines, .. secondSplines], runs[0], runs[1]);
            if (ProvesNestedSweepProfile(second, first, normal, clearance))
                return new([.. firstSplines, .. secondSplines], runs[1], runs[0]);
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error))
        {
            return null;
        }
        return null;
    }

    private static bool ProvesNestedSweepProfile(ReadOnlySpan<ICurve3d> outer, ReadOnlySpan<ICurve3d> inner,
        RoundedVector3d normal, double clearance)
    {
        var first = (LineSegment3d)outer[0];
        var second = (LineSegment3d)outer[1];
        var turn = Difference(first.End, first.Start).Cross(Difference(second.End, second.Start)).Dot(normal);
        if (!turn.IsFinite || (turn.Low <= 0 && turn.High >= 0))
            return false;
        var winding = turn.Low > 0 ? 1d : -1d;

        for (var i = 0; i < outer.Length; i++)
        {
            var edge = (LineSegment3d)outer[i];
            var inward = normal.Cross(Difference(edge.End, edge.Start)) * winding;
            var minimum = inward.ScaledLength() * clearance;
            if (!minimum.IsFinite || !(minimum.Low > 0))
                return false;

            // These supporting half-planes prove convexity and certify every inner line by its two endpoints.
            var next = (i + 1) % outer.Length;
            for (var j = 0; j < outer.Length; j++)
            {
                if (j != i && j != next && !ClearsPlane(((LineSegment3d)outer[j]).Start, 0))
                    return false;
            }
            foreach (var curve in inner)
                if (!ClearsPlane(((LineSegment3d)curve).Start, minimum.High))
                    return false;

            bool ClearsPlane(Point3d point, double required)
            {
                var distance = inward.Dot(Difference(point, edge.Start));
                return distance.IsFinite && distance.Low > required;
            }
        }
        return true;

        static RoundedVector3d Difference(Point3d to, Point3d from) => new RoundedVector3d(to) - new RoundedVector3d(from);
    }

    private static PlacedSweepResult? TryRecoverClosedFollowSweep(ReadOnlySpan<ICurve3d> profile,
        ReadOnlySpan<SweepPathSegment> segments, double modelTolerance, double proofTolerance, ClosedNestedSweepSection? nestedSection)
    {
        if (nestedSection is not { } nested)
            return TryClosedSweepWalls(profile, segments, modelTolerance, proofTolerance);

        try
        {
            if (TryClosedSweepWalls(profile[nested.Outer], segments, modelTolerance, proofTolerance) is not { } outer ||
                TryClosedSweepWalls(profile[nested.Hole], segments, modelTolerance, proofTolerance) is not { } hole)
                return null;

            var body = Brep.Boolean(outer.Body, hole.Body, BrepBooleanOperation.Difference, modelTolerance);
            if (body.Faces.Length == outer.Body.Faces.Length + hole.Body.Faces.Length &&
                body.Edges.Length == outer.Body.Edges.Length + hole.Body.Edges.Length &&
                body.Vertices.Length == outer.Body.Vertices.Length + hole.Body.Vertices.Length && body.IsManifoldSolid &&
                body.GetMaterialCensus() == (1, 1) && IsValidClosedSweep(body))
                return new(body, outer.Placements, SweepRoute.Segmented);
        }
        catch (Exception error) when (IsClosedSweepGeometryFailure(error) || error is InvalidOperationException)
        {
            // An uncertified subtraction leaves the original fitted result available to the caller.
        }
        return null;
    }
}
