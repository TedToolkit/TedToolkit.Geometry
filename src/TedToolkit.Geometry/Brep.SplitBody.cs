// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the planar slice and two-sided result of solidcore-ops/src/split.rs and boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Splits the solid with a bounded planar tool and closes each part with the section faces.</summary>
    /// <param name="plane">The plane whose U cross V direction defines the positive side.</param>
    /// <param name="domain">The finite positive-area rectangle in the plane's coordinates.</param>
    /// <param name="cancellationToken">Cancels intersection, face classification, and boundary assembly.</param>
    /// <returns>The negative and positive parts in that order. A missed tool returns this snapshot in both
    /// slots. Returns <see langword="null"/> when the tool meets the solid without dividing it.</returns>
    /// <exception cref="ArgumentNullException">The plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tool rectangle is invalid.</exception>
    /// <exception cref="NotSupportedException">This snapshot has no closed manifold material boundary or the cut is unsupported.</exception>
    /// <exception cref="ArithmeticException">The tool or section cannot be represented at the available precision.</exception>
    /// <exception cref="InvalidOperationException">The cut could not be classified or assembled.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public (Brep Negative, Brep Positive)? SplitBody(PlanarSurface3d plane, Bounds2d domain, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        return SplitByPlanarSheet(CreateSplitTool(plane, domain), plane, cancellationToken, domain);
    }

    /// <summary>Splits the solid with a bounded planar sheet or an oriented chain of joined spline extrusions.</summary>
    /// <param name="sheet">A distinct sheet whose actual trim boundary covers the cut.</param>
    /// <param name="face">The face whose surface chart defines the positive side.</param>
    /// <param name="cancellationToken">Cancels intersection, face classification, and boundary assembly.</param>
    /// <returns>The negative and positive parts in that order, this snapshot twice for a miss, or
    /// <see langword="null"/> when the sheet meets the solid without dividing it.</returns>
    /// <remarks>A joined extrusion sheet must share a coordinate-axis-aligned direction in its V charts.
    /// Its U profiles must be strictly monotone along another coordinate axis. The joined sheet must
    /// cover the solid's full extent along both axes.</remarks>
    /// <exception cref="ArgumentNullException">The sheet is null.</exception>
    /// <exception cref="ArgumentException">The sheet is this snapshot or has invalid sheet topology.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the sheet.</exception>
    /// <exception cref="NotSupportedException">The sheet geometry or the solid is outside the supported split configurations.</exception>
    /// <exception cref="ArithmeticException">The section cannot be represented at the available precision.</exception>
    /// <exception cref="InvalidOperationException">The cut could not be classified or assembled.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public (Brep Negative, Brep Positive)? SplitBodyBySheet(Brep sheet, BrepFaceId face, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        cancellationToken.ThrowIfCancellationRequested();
        if (ReferenceEquals(this, sheet) || !sheet.IsSheet)
            throw new ArgumentException("A distinct sheet is required.", nameof(sheet));
        var selected = sheet.RequireFaceForQuery(face);
        if (sheet.Faces.Length > 1)
            return SplitByJoinedExtrusionSheet(sheet, cancellationToken);
        var plane = selected.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(selected.Surface, relativeTolerance: 0) ??
            throw new NotSupportedException("The slicing sheet must have an affine planar support.");
        return SplitByPlanarSheet(sheet, plane, cancellationToken);
    }

    private (Brep Negative, Brep Positive)? SplitByPlanarSheet(Brep sheet, PlanarSurface3d plane, CancellationToken cancellationToken,
        Bounds2d? rectangle = null, bool classifyShallowCaps = false)
    {
        if (!IsManifoldSolid)
            throw new NotSupportedException("A body split requires closed manifold material boundaries.");
        var tolerance = Tolerance > 0 ? Tolerance : DefaultTolerance;
        var normal = plane.Normal;
        if (rectangle is { } domain && TrySplitAxialBody(plane, normal, domain, tolerance, cancellationToken) is { } axial)
            return axial;
        var intersections = ProtoTopologyManager.IntersectBodyFaces(this, sheet, tolerance, cancellationToken);
        if (intersections.Edges.IsEmpty)
        {
            if (!sheet.TryGetFaceInteriorPoint(new(0), out var sample))
                throw new InvalidOperationException("The slicing sheet has no measurable interior point.");
            return IsMaterial(sample.Point) ? null : (this, this);
        }
        if (!intersections.CoincidentFaces.IsEmpty)
            return intersections.CoincidentFaces.Length == 1 && rectangle is { } window
                ? TrySplitCoplanarShoulder(plane, window, tolerance, cancellationToken)
                    ?? TrySplitCoplanarStep(plane, window, tolerance, cancellationToken)
                : null;

        var graph = intersections.Topology;
        var degrees = new Dictionary<ProtoVertexId, int>();
        foreach (var id in intersections.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = graph.GetEdge(id);
            if (edge.Start is not { } start || edge.End is not { } end)
                return null;
            degrees[start] = degrees.GetValueOrDefault(start) + 1;
            degrees[end] = degrees.GetValueOrDefault(end) + 1;
        }
        if (degrees.Values.Any(degree => degree != 2))
            return null;

        var body = graph.ImprintFaceSections(this, intersections.Edges.AsSpan(), cancellationToken);
        var tool = graph.ImprintFaceSections(sheet, intersections.Edges.AsSpan(), cancellationToken);
        var negative = new List<BrepFaceUse>();
        var positive = new List<BrepFaceUse>();
        foreach (var material in ReadMaterialSides(body.Body))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (material is not { } side || !body.Body.TryGetFaceInteriorPoint(side.Face, out var sample))
                throw new InvalidOperationException("A cut body face has no measurable material side.");
            var distance = sample.Point.OffsetFrom(plane.Origin).Dot(normal);
            if (classifyShallowCaps && Math.Abs(distance) <= tolerance && ReadJoinPlane(body.Body.GetFace(side.Face)) is not null)
                distance = body.Body.ReadShallowSplitCapSide(side.Face, plane.Origin, normal, tolerance, cancellationToken);
            if (!double.IsFinite(distance) || Math.Abs(distance) <= tolerance)
                throw new NotSupportedException("A cut body face does not resolve to one side of the sheet.");
            (distance < 0 ? negative : positive).Add(side with { IsReversed = !side.IsReversed });
        }

        var caps = new List<BrepFaceUse>();
        for (var i = 0; i < tool.Body._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(i);
            if (!tool.Body.TryGetFaceInteriorPoint(face, out var sample))
                throw new InvalidOperationException("A cut sheet face has no measurable interior point.");
            if (IsMaterial(sample.Point))
                caps.Add(new(face, false));
        }
        if (caps.Count == 0 || negative.Count == 0 || positive.Count == 0)
            return null;

        var capEdges = caps.SelectMany(side => tool.Body.GetFaceEdgeIds(side.Face)).ToHashSet();
        var mates = new List<BooleanEdgeMate>();
        foreach (var id in intersections.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!tool.Edges.TryGetValue((id, true), out var cap) || !body.Edges.TryGetValue((id, false), out var wall))
                return null;
            if (capEdges.Remove(cap))
            {
                var first = body.Body.GetEdge(wall);
                var second = tool.Body.GetEdge(cap);
                if (!ReferenceEquals(first.Curve, second.Curve) || first.Interval != second.Interval)
                    throw new NotSupportedException("The two sides of a section require the same increasing guide.");
                mates.Add(new(wall, cap, false));
            }
        }
        if (capEdges.Count > 0 || mates.Count != intersections.Edges.Length)
            return null;
        var back = AssembleBooleanBoundary(body.Body, tool.Body, negative.ToArray(), caps.ToArray(), mates, tolerance, cancellationToken);
        var front = AssembleBooleanBoundary(body.Body, tool.Body, positive.ToArray(),
            caps.Select(side => side with { IsReversed = true }).ToArray(), mates, tolerance, cancellationToken);
        return (back, front);

        bool IsMaterial(Point3d point)
        {
            var location = ClassifyPoint(point, includeBoundary: false, tolerance: tolerance, bodyTolerance: tolerance);
            if (location.Region is not { } region)
                throw new InvalidOperationException("A point on the slicing sheet could not be classified against the body.");
            return !GetRegion(region).IsVoid;
        }
    }

    // A completely imprinted cap can have a shallow lens whose chosen interior point falls in the cut tolerance band.
    private double ReadShallowSplitCapSide(BrepFaceId face, Point3d origin, Vector3d normal, double tolerance,
        CancellationToken cancellationToken)
    {
        var negative = 0d;
        var positive = 0d;
        foreach (var id in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            var interval = edge.Interval;
            var reach = Math.Max(tolerance, edge.Tolerance);
            if (!Read(edge.Curve.Evaluate(interval.Min), reach) ||
                !Read(edge.Curve.Evaluate(interval.Midpoint), reach) ||
                !Read(edge.Curve.Evaluate(interval.Max, SplineKnotSide.Left), reach) ||
                (negative < 0 && positive > 0))
                return 0;
        }
        return negative + positive;

        bool Read(Point3d point, double reach)
        {
            var distance = point.OffsetFrom(origin).Dot(normal);
            if (!double.IsFinite(distance))
                return false;
            if (distance < -reach)
                negative = Math.Min(negative, distance);
            else if (distance > reach)
                positive = Math.Max(positive, distance);
            return true;
        }
    }

    private (Brep Negative, Brep Positive)? TrySplitAxialBody(PlanarSurface3d plane, Vector3d normal, Bounds2d domain, double tolerance,
        CancellationToken cancellationToken)
    {
        if (ReadAxialBody(this, null, tolerance, cancellationToken) is not { } axial)
            return null;
        if (normal.Cross(axial.Axis.ZAxis).Length > 1e-12)
            return null;
        var interval = axial.Interval;
        var height = plane.Origin.OffsetFrom(axial.Axis.Origin).Dot(axial.Axis.ZAxis);
        if (!(height - interval.Min > tolerance && interval.Max - height > tolerance))
            return null;
        // A rectangle containing the outer rim's projected positive-weight control hull covers the complete section.
        var outer = axial.Walls[0].Section(interval, height);
        foreach (var point in outer.ControlPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!domain.Contains(plane.GetParameters(point)) || Math.Abs(point.OffsetFrom(plane.Origin).Dot(normal)) > tolerance)
                return null;
        }
        var lower = SliceAxialBody(axial, new(interval.Min, height), cancellationToken);
        var upper = SliceAxialBody(axial, new(height, interval.Max), cancellationToken);
        return normal.Dot(axial.Axis.ZAxis) > 0 ? (lower, upper) : (upper, lower);
    }
}
