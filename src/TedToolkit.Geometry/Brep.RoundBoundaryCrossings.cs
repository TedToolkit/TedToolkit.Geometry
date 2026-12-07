// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/round_room.rs::boundary_crossings and rounds_cross.

namespace TedToolkit.Geometry;

/// <summary>A non-joint meeting of two boundary edges of a planar face.</summary>
/// <param name="Face">The face whose boundary was checked.</param>
/// <param name="FirstEdge">The first edge in face boundary order.</param>
/// <param name="SecondEdge">The other edge in the pair.</param>
/// <param name="Point">The meeting evaluated on the first edge.</param>
public readonly record struct BrepRoundBoundaryCrossing(BrepFaceId Face, BrepEdgeId FirstEdge, BrepEdgeId SecondEdge, Point3d Point);

public sealed partial class Brep
{
    /// <summary>Finds meetings between distinct boundary edges of the given planar face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="cancellationToken">Cancels between queries.</param>
    /// <returns>Witnesses from all loops at the larger tolerance of each pair. Nonplanar faces have no result.</returns>
    /// <remarks>A meeting near a vertex both edges share is their joint. Edges with equal coordinates and
    /// separate vertex IDs can still cross. A coincident interval contributes its first point in curve order.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">A boundary curve or an intersection cannot be evaluated.</exception>
    /// <exception cref="NotSupportedException">A boundary curve has no exact spline representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepRoundBoundaryCrossing[] FindPlanarBoundaryCrossings(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        var crossings = new List<BrepRoundBoundaryCrossing>();
        AppendCrossings(face, crossings, cancellationToken);
        return crossings.ToArray();
    }

    /// <summary>Checks the faces made by a round and every face sharing one of their edges.</summary>
    /// <param name="roundedFaces">The IDs of the faces made by the round in this snapshot.</param>
    /// <param name="cancellationToken">Cancels between queries.</param>
    /// <returns>Boundary crossing witnesses in face-ID order. Each neighboring face is checked once.</returns>
    /// <inheritdoc cref="FindPlanarBoundaryCrossings(BrepFaceId, CancellationToken)" path="/exception"/>
    public BrepRoundBoundaryCrossing[] FindRoundBoundaryCrossings(ReadOnlySpan<BrepFaceId> roundedFaces,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var faces = new SortedSet<int>();
        var inspected = new HashSet<BrepFaceId>();
        foreach (var face in roundedFaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!inspected.Add(face))
                continue;
            _ = RequireFaceForQuery(face);
            faces.Add(face.Index);
            foreach (var edge in GetFaceEdgeIds(face))
                foreach (var use in GetRadialEdgeUses(edge))
                    faces.Add(use.Face.Index);
        }

        var crossings = new List<BrepRoundBoundaryCrossing>();
        foreach (var face in faces)
            AppendCrossings(new(face), crossings, cancellationToken);
        return crossings.ToArray();
    }

    private void AppendCrossings(BrepFaceId face, List<BrepRoundBoundaryCrossing> crossings, CancellationToken cancellationToken)
    {
        var support = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        if (support.ProceduralBlend is not null || support.ProceduralSweep is not null ||
            support.Plane is null && !support.Surface.IsPlanar())
            return;

        var edges = GetFaceEdgeIds(face).Distinct().ToArray();
        var curves = new BSplineCurve[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(edges[i]);
            curves[i] = ExactBoundarySpline(edge) ?? BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) ??
                throw new NotSupportedException("The boundary edge has no exact spline representation.");
        }
        for (var i = 0; i < edges.Length; i++)
        {
            var first = GetEdge(edges[i]);
            var curve = curves[i];
            for (var j = i + 1; j < edges.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var second = GetEdge(edges[j]);
                var tolerance = Math.Max(first.Tolerance, second.Tolerance);
                if (ReferenceEquals(curve, curves[j]))
                {
                    AddMeeting(curve.Evaluate(curve.DomainStart), j, second, tolerance);
                    continue;
                }
                var intersections = curve.IntersectCurve(curves[j], tolerance);
                foreach (var point in intersections.Points)
                    AddMeeting(point.FirstPoint, j, second, tolerance);
                foreach (var overlap in intersections.LinearOverlaps.Concat(intersections.CurvedOverlaps))
                    AddMeeting(curve.Evaluate(overlap.FirstParameters.Min), j, second, tolerance);
            }

            void AddMeeting(Point3d point, int j, BrepEdge second, double tolerance)
            {
                if (!IsJoint(first.StartVertex) && !IsJoint(first.EndVertex))
                    crossings.Add(new(face, edges[i], edges[j], point));

                bool IsJoint(BrepVertexId? vertex) => vertex is { } id &&
                    (id == second.StartVertex || id == second.EndVertex) && GetVertex(id).Point.OffsetFrom(point).Length <= tolerance;
            }
        }
    }
}
