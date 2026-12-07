// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts face tests 37-39 in topology/face/p4.rs, topology/face/assert_tests.rs,
// and topology/brep/validation/assert_valid/face.rs.

namespace TedToolkit.Geometry;

/// <summary>A failed relationship between two boundary loops of a face.</summary>
public enum BrepFaceLoopIssueKind
{
    /// <summary>The inner loop's sample lies outside the outer loop.</summary>
    OutsideOuterLoop,
    /// <summary>The inner loop's sample meets the outer loop.</summary>
    OnOuterBoundary,
    /// <summary>The inner loop's sample lies inside another inner loop.</summary>
    NestedInnerLoop,
    /// <summary>Two loops meet in the face's UV chart.</summary>
    IntersectingTrims,
    /// <summary>Two loops use the same topological vertex.</summary>
    SharedVertex,
}

/// <summary>A diagnostic identifying two loops and an available witness.</summary>
/// <param name="Kind">The failed relationship.</param>
/// <param name="Loop">The offending loop.</param>
/// <param name="OtherLoop">The second loop in the comparison.</param>
/// <param name="Parameters">The UV sample or isolated intersection, when available.</param>
/// <param name="Vertex">The shared vertex, when found.</param>
public readonly record struct BrepFaceLoopIssue(BrepFaceLoopIssueKind Kind, BrepLoopId Loop, BrepLoopId OtherLoop,
    Point2d? Parameters = null, BrepVertexId? Vertex = null);

public sealed partial class Brep
{
    /// <summary>Checks a face for incorrectly nested loops, shared vertices, and optionally intersecting UV trims.</summary>
    /// <param name="face">The face in this body.</param>
    /// <param name="checkIntersections">Runs the additional pairwise UV trim intersection test when true.</param>
    /// <param name="cancellationToken">Cancels the loop and trim-pair scans.</param>
    /// <returns>The first issue found by each enabled check.</returns>
    /// <remarks>Nesting uses one midpoint sample per inner loop. Unavailable trims and unresolved classifications
    /// are skipped. A finite UV trim contact is reported even when the two loops use distinct vertices.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceLoopIssue[] CheckFaceLoops(BrepFaceId face, bool checkIntersections = false,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        if (entity.Loops.Length < 2)
            return [];
        var issues = new List<BrepFaceLoopIssue>(3);
        if (FindLoopNestingIssue(entity, cancellationToken) is { } nesting)
            issues.Add(nesting);
        if (checkIntersections && FindLoopIntersection(entity, cancellationToken) is { } intersection)
            issues.Add(intersection);
        if (FindSharedLoopVertex(entity, cancellationToken) is { } shared)
            issues.Add(shared);
        return issues.ToArray();
    }

    private BrepFaceLoopIssue? FindLoopNestingIssue(BrepFace face, CancellationToken cancellationToken)
    {
        var loops = face.Loops;
        for (var i = 1; i < loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadLoopNestingSample(face, GetLoop(loops[i]), cancellationToken) is not { } sample)
                continue;
            var outer = ClassifyLoopNestingSample(face, loops[0], sample);
            if (outer is BrepLoopUvLocation.Outside or BrepLoopUvLocation.Boundary)
                return new(outer == BrepLoopUvLocation.Outside ? BrepFaceLoopIssueKind.OutsideOuterLoop :
                    BrepFaceLoopIssueKind.OnOuterBoundary, loops[i], loops[0], sample);
            for (var j = 1; j < loops.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (j != i && ClassifyLoopNestingSample(face, loops[j], sample) == BrepLoopUvLocation.Inside)
                    return new(BrepFaceLoopIssueKind.NestedInnerLoop, loops[i], loops[j], sample);
            }
        }
        return null;
    }

    private Point2d? ReadLoopNestingSample(BrepFace face, BrepLoop loop, CancellationToken cancellationToken)
    {
        if (loop.Vertex.HasValue)
            return null;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = ReadDirectedLoopTrim(loop, i, face.FirstSideIsReversed);
            if (!trim.Edge.HasValue)
                continue;
            try
            {
                var curve = trim.ParameterCurve ?? TryRecoverLoopParameterCurve(face, trim, Tolerance);
                if (curve is null)
                    continue;
                var uv = EvaluateParameterTrim(trim with { ParameterCurve = curve }, .5);
                if (double.IsFinite(uv.X) && double.IsFinite(uv.Y))
                    return uv;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                // An unavailable trim leaves the next edge use eligible to supply the sample.
            }
        }
        return null;
    }

    private BrepLoopUvLocation ClassifyLoopNestingSample(BrepFace face, BrepLoopId id, Point2d sample)
    {
        var loop = GetLoop(id);
        if (loop.Vertex.HasValue || loop.TrimCount == 0)
            return BrepLoopUvLocation.Outside;
        try
        {
            return ClassifyLoopUv(face, loop, sample, Tolerance).Location;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return BrepLoopUvLocation.Undetermined;
        }
    }

    private BrepFaceLoopIssue? FindSharedLoopVertex(BrepFace face, CancellationToken cancellationToken)
    {
        var owners = new Dictionary<BrepVertexId, BrepLoopId>();
        foreach (var id in face.Loops)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetLoop(id);
            if (Register(loop.Vertex, id) is { } pointLoop)
                return pointLoop;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is { } edge)
                {
                    var spatial = GetEdge(edge);
                    if ((Register(spatial.StartVertex, id) ?? Register(spatial.EndVertex, id)) is { } shared)
                        return shared;
                }
                else if (Register(trim.SingularVertex, id) is { } pole)
                    return pole;
            }
        }
        return null;

        BrepFaceLoopIssue? Register(BrepVertexId? vertex, BrepLoopId loop)
        {
            if (vertex is { } id && !owners.TryAdd(id, loop) && owners[id] != loop)
                return new(BrepFaceLoopIssueKind.SharedVertex, loop, owners[id], Vertex: id);
            return null;
        }
    }

    private BrepFaceLoopIssue? FindLoopIntersection(BrepFace face, CancellationToken cancellationToken,
        bool requireResolved = false)
    {
        var loops = face.Loops;
        var trimSets = new LoopTrimSet?[loops.Length];
        var domain = face.NurbsForm.ActiveSurfaceBounds;
        var (_, du, dv) = ReadBoundaryPartials(face, domain.Midpoint, SplineKnotSide.Right);
        var alongU = du.Length > dv.Length;
        var speed = alongU ? du.Length : dv.Length;
        var tolerance = speed < 1e-12 ? (alongU ? domain.Width : domain.Height) / 100 : Tolerance / speed;
        if (!double.IsFinite(tolerance))
        {
            if (requireResolved)
                throw new ArithmeticException("The UV tolerance exceeds the available precision.");
            return null;
        }
        var margin = 2 * tolerance;
        for (var i = 0; i < loops.Length - 1; i++)
        {
            var first = trimSets[i] ??= ReadLoopTrims(face, GetLoop(loops[i]), cancellationToken, requireResolved);
            if (first.Trims.Length == 0)
                continue;
            for (var j = i + 1; j < loops.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var second = trimSets[j] ??= ReadLoopTrims(face, GetLoop(loops[j]), cancellationToken, requireResolved);
                if (second.Trims.Length == 0 || first.Bounds.IsDisjointFrom(second.Bounds, margin))
                    continue;
                foreach (var a in first.Trims)
                foreach (var b in second.Trims)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (a.Bounds.IsDisjointFrom(b.Bounds, margin))
                        continue;
                    if (ReferenceEquals(a.Curve, b.Curve))
                        return new(BrepFaceLoopIssueKind.IntersectingTrims, loops[i], loops[j]);
                    try
                    {
                        var contact = a.Curve.IntersectCurve(b.Curve, tolerance);
                        if (contact.Points is [var point, ..])
                            return new(BrepFaceLoopIssueKind.IntersectingTrims, loops[i], loops[j],
                                new Point2d(point.FirstPoint.X, point.FirstPoint.Y));
                        if (contact.LinearOverlaps.Length != 0 || contact.CurvedOverlaps.Length != 0)
                            return new(BrepFaceLoopIssueKind.IntersectingTrims, loops[i], loops[j]);
                    }
                    catch (Exception error) when (!requireResolved && error is (ArithmeticException or NotSupportedException))
                    {
                        // The other trim pairs remain eligible when this solver cannot classify a contact.
                    }
                }
            }
        }
        return null;
    }

    private LoopTrimSet ReadLoopTrims(BrepFace face, BrepLoop loop, CancellationToken cancellationToken, bool requireResolved)
    {
        var trims = new List<(BSplineCurve Curve, Bounds3d Bounds)>();
        var bounds = Bounds3d.Empty;
        var resolution = FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds);
        for (var i = 0; i < loop.TrimCount && !loop.Vertex.HasValue; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (!trim.Edge.HasValue)
                continue;
            try
            {
                var curve = trim.ParameterCurve ?? TryRecoverLoopParameterCurve(face, trim, Tolerance);
                if (curve is null)
                {
                    if (requireResolved)
                        throw new NotSupportedException("A loop trim could not be recovered in UV.");
                    continue;
                }
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), resolution);
                if (NeedsUvProjection(spline.ControlPoints))
                {
                    var projected = Array.ConvertAll(spline.ControlPoints.ToArray(), point => new Point3d(point.X, point.Y, 0));
                    spline = new BSplineCurve(spline.Degree, projected, spline.Knots, spline.Weights);
                }
                var box = Bounds3d.Empty;
                foreach (var point in spline.ControlPoints)
                    box = box.Include(point);
                bounds = bounds.Union(box);
                trims.Add((spline, box));
            }
            catch (Exception error) when (!requireResolved && error is (ArithmeticException or NotSupportedException))
            {
                // Skip the missing trim and retain the usable portions of the loop.
            }
        }
        return new(trims.ToArray(), bounds);

        static bool NeedsUvProjection(ReadOnlySpan<Point3d> controls)
        {
            foreach (var point in controls)
                if (point.Z != 0)
                    return true;
            return false;
        }
    }

    private sealed record LoopTrimSet((BSplineCurve Curve, Bounds3d Bounds)[] Trims, Bounds3d Bounds);
}
