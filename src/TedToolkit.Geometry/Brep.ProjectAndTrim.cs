// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p10.rs::project_and_trim and primitive/api_trim_ops.rs.

namespace TedToolkit.Geometry;

/// <summary>Chooses which faces to retain after a parallel projection divides a body.</summary>
public enum ProjectedTrimMode
{
    /// <summary>Retains the side occupied by the reference point.</summary>
    KeepReferenceSide,
    /// <summary>Removes the side occupied by the reference point.</summary>
    RemoveReferenceSide,
    /// <summary>Retains the fragments on both sides.</summary>
    Split,
}

public sealed partial class Brep
{
    /// <summary>Projects a bounded curve, imprints its cuts, and optionally removes faces on one side.</summary>
    /// <param name="curve">The oriented spatial cutter with a finite parameter interval.</param>
    /// <param name="direction">The finite projection direction, longer than 1e-12. Both senses are searched.</param>
    /// <param name="reference">A finite point on the side selected for retention or removal.</param>
    /// <param name="mode">Which sides to retain. A split ignores the reference point.</param>
    /// <param name="tolerance">The optional model distance in [1e-9, 1000], defaulting to a quarter of the body tolerance.</param>
    /// <param name="cancellationToken">Cancels projection, partitioning, and face classification.</param>
    /// <returns>The edited snapshot. The result can be an open sheet or a body with no faces.</returns>
    /// <remarks>Curves that divide faces use the same partitioning and UV recovery as <see cref="SplitFaceByCurves"/>.
    /// An open cut that ends inside a face is retained as two opposite uses of one edge. Such a face can be
    /// classified by its closest point to the line through the reference in the projection direction.</remarks>
    /// <exception cref="ArgumentNullException">The cutter is null.</exception>
    /// <exception cref="ArgumentException">The direction, reference point, or cutter is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode, tolerance, or cutter extent is invalid.</exception>
    /// <exception cref="InvalidOperationException">The reference side cannot be resolved.</exception>
    /// <exception cref="NotSupportedException">A support or a partition cannot be represented.</exception>
    /// <exception cref="ArithmeticException">A projection or classification cannot be evaluated at the available precision.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep ProjectAndTrim(ICurve3d curve, Vector3d direction, Point3d reference, ProjectedTrimMode mode = ProjectedTrimMode.KeepReferenceSide,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!direction.TryNormalizeDirection(out var axis) || !(direction.Length > 1e-12))
            throw new ArgumentException("The projection direction must be finite and longer than 1e-12.", nameof(direction));
        if (!Enum.IsDefined(mode))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (mode != ProjectedTrimMode.Split && !reference.IsFinite)
            throw new ArgumentException("The reference point must be finite.", nameof(reference));
        var zone = tolerance ?? Math.Clamp(Tolerance * .25, 1e-9, 1000);
        if (!(zone is >= 1e-9 and <= 1000))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();

        var sourceCurve = ProjectedCurveQueries.ReadCurve(curve, zone);
        var body = this;
        var projected = ProjectCurve(sourceCurve, axis, tolerance: zone, cancellationToken: cancellationToken);
        var slits = new HashSet<ICurve3d>(ReferenceEqualityComparer.Instance);
        // The planar partition inserts fragments at the source index, shifting subsequent face IDs.
        foreach (var group in projected.GroupBy(hit => hit.Face).OrderByDescending(group => group.Key.Index))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cuts = group.Select(hit => hit.Curve).ToArray();
            var fragments = new[] { group.Key };
            if (body.SplitFaceByCurves(group.Key, cuts, zone, cancellationToken) is { } split)
            {
                body = split.Body;
                fragments = split.Regions.Select(fragment => fragment.Face).ToArray();
            }
            foreach (var face in fragments)
            foreach (var section in group)
                body = body.InstallProjectedSlits(face, section, Math.Max(zone, body.Tolerance), slits, cancellationToken);
        }
        if (mode == ProjectedTrimMode.Split || body.Faces.IsEmpty)
            return body;
        var side = ProjectedCurveQueries.FindProjectedSide(sourceCurve, reference, axis, zone)
            ?? throw new InvalidOperationException("The reference point has no resolved side of the projected curve.");
        var remove = new List<BrepFaceId>();
        for (var i = 0; i < body._faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(i);
            var match = body.IsOnProjectedReferenceSide(face, sourceCurve, axis, reference, side, zone, slits, cancellationToken);
            if (match == (mode == ProjectedTrimMode.RemoveReferenceSide))
                remove.Add(face);
        }
        if (remove.Count == 0)
            return body;
        if (remove.Count == body.Faces.Length && body._shells.All(shell => shell.WireEdges.IsEmpty && !shell.Vertex.HasValue))
            return CreateEmptyBody(body.Tolerance);
        return body.RemoveFaces(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(remove), cancellationToken);
    }

    private bool IsOnProjectedReferenceSide(BrepFaceId id, BSplineCurve cutter, Vector3d axis, Point3d reference,
        ProjectedCurveSide referenceSide, double tolerance, HashSet<ICurve3d> slits, CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var (vertices, edges) = GetFaceBoundary(face);
        var left = false;
        var right = false;
        foreach (var vertexId in vertices)
        {
            var vertex = GetVertex(vertexId);
            Vote(vertex.Point, vertex.Tolerance);
        }
        if (!left && !right)
            foreach (var idOnFace in edges)
            {
                var edge = GetEdge(idOnFace);
                Vote(edge.Curve.Evaluate(edge.Interval.Midpoint), edge.Tolerance);
            }
        if (left != right && !edges.Any(edge => slits.Contains(GetEdge(edge).Curve)))
            return left == (referenceSide == ProjectedCurveSide.Left);

        var sample = ClosestToProjectedReference(face, edges, axis, reference, tolerance, cancellationToken);
        return sample is { } point &&
            ProjectedCurveQueries.FindProjectedSide(cutter, point, axis, 5 * tolerance) == referenceSide;

        void Vote(Point3d point, double featureTolerance)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var result = ProjectedCurveQueries.FindProjectedSide(cutter, point, axis, 5 * (tolerance + featureTolerance));
            left |= result == ProjectedCurveSide.Left;
            right |= result == ProjectedCurveSide.Right;
        }
    }

    private Point3d? ClosestToProjectedReference(BrepFace face, ReadOnlySpan<BrepEdgeId> edges, Vector3d axis,
        Point3d reference, double tolerance, CancellationToken cancellationToken)
    {
        var surface = face.Surface;
        var region = new FaceUvRegion(this, face);
        var controls = surface.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = default(Point3d).Along(ProjectedCurveQueries.ProjectOffset(controls[i].OffsetFrom(reference), axis), 1);
        var projected = BSplineSurface.CreateUnclamped(surface.DegreeU, surface.DegreeV, controls, surface.KnotsU, surface.KnotsV,
            surface.Weights);
        var best = double.PositiveInfinity;
        Point3d? point = null;
        foreach (var hit in projected.SolvePoint(default, domain: region.Domain))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uv = hit.Parameters.Min;
            if (region.Contains(uv))
                Consider(surface.Evaluate(uv.X, uv.Y), hit.Distance);
        }
        var plane = PlaneProjection3d.Parallel(reference, axis);
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            var curve = BrepCurveGeometry.ToBoundedSpline(edge, tolerance);
            foreach (var hit in curve.SolveProjectedPoint(reference, plane, new(SingleResult: true)))
                Consider(hit.Point, hit.Distance);
        }
        return point;

        void Consider(Point3d candidate, double distance)
        {
            if (distance < best)
                (point, best) = (candidate, distance);
        }
    }
}
