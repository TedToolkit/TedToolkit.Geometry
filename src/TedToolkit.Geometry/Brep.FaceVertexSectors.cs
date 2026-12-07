// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/vertexuse.rs::compute_uv_sector and is_sector_missing_seam.

namespace TedToolkit.Geometry;

/// <summary>The edge and UV direction of one arm extending from a face vertex.</summary>
/// <param name="Edge">The spatial edge, or null for a point loop.</param>
/// <param name="TrimIndex">The occurrence's index in the selected side's traversal order, or null for a point loop.</param>
/// <param name="EdgeParameter">The corner parameter in the spatial edge's original interval, when present.</param>
/// <param name="Parameters">The UV representative of the vertex along this arm.</param>
/// <param name="Direction">The inward unit UV direction, or zero when the direction cannot be resolved.</param>
public readonly record struct BrepFaceSectorArm(BrepEdgeId? Edge, int? TrimIndex, double? EdgeParameter,
    Point2d Parameters, Vector2d Direction);

/// <summary>Describes the sector between the two boundary arms at a face vertex.</summary>
/// <param name="Vertex">The topological vertex.</param>
/// <param name="Begin">The arm on the trim starting at the vertex.</param>
/// <param name="End">The arm on the incoming trim, directed from the vertex back into that trim.</param>
/// <param name="AngleRadians">The UV angle in the range from zero through a full turn.</param>
/// <param name="Seams">The periodic directions whose seams contain the begin representative.</param>
/// <param name="MissingSeams">The seams the sector crosses transversely without an edge along the seam.</param>
/// <param name="IsOnPole">Whether the vertex projects to a singular location on the support.</param>
public readonly record struct BrepFaceVertexSector(BrepVertexId Vertex, BrepFaceSectorArm Begin, BrepFaceSectorArm End,
    double AngleRadians, SurfaceSeamDirections Seams, SurfaceSeamDirections MissingSeams, bool IsOnPole);

public sealed partial class Brep
{
    /// <summary>Evaluates the corner sector associated with a directed face vertex occurrence.</summary>
    /// <param name="faceUse">The face and side determining the boundary direction.</param>
    /// <param name="loop">The loop that contains the occurrence.</param>
    /// <param name="index">The starting trim's index in that traversal, or zero for a point loop.</param>
    /// <param name="sector">The projected arms, angle, and seam information on success.</param>
    /// <param name="cancellationToken">Cancels edge, projection, and pole searches.</param>
    /// <returns>True when the sector has two spatial arms or is a projected point loop.</returns>
    /// <remarks>Point loops and distinct uses of the same spatial edge at the corner enclose a full turn.
    /// The arms may use different UV representatives of the same vertex on a seam or at a pole.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to a different face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face or traversal index is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public bool TryGetFaceVertexSector(BrepFaceUse faceUse, BrepLoopId loop, int index, out BrepFaceVertexSector sector,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        sector = default;
        var face = RequireFaceForQuery(faceUse.Face);
        var boundary = GetFaceLoop(faceUse, loop);
        if ((uint)index >= (uint)(boundary.Vertex.HasValue ? 1 : boundary.TrimCount))
            throw new ArgumentOutOfRangeException(nameof(index));
        var reversed = faceUse.IsReversed;
        if (!TryProjectFaceVertexUse(face, boundary, reversed, index, out var vertex, cancellationToken))
            return false;
        if (boundary.Vertex.HasValue)
        {
            var arm = new BrepFaceSectorArm(null, null, null, vertex.Parameters, new(1, 0));
            sector = new(vertex.Vertex, arm, arm, Math.Tau, SurfaceSeamDirections.None, SurfaceSeamDirections.None, false);
            return true;
        }
        var beginTrim = ReadDirectedLoopTrim(boundary, index, reversed);
        if (beginTrim.Edge is not { } beginEdge)
            return false;

        // A singular UV trim represents the intervening point, not a separate spatial arm.
        var previous = index;
        BrepTrim endTrim;
        do
        {
            cancellationToken.ThrowIfCancellationRequested();
            previous = (previous + boundary.TrimCount - 1) % boundary.TrimCount;
            endTrim = ReadDirectedLoopTrim(boundary, previous, reversed);
        } while (endTrim.Edge is null);
        var endEdge = endTrim.Edge.Value;
        var mateIndex = boundary.TrimCount - 1 - previous;
        if (!TryProjectFaceVertexUse(face, boundary, !reversed, mateIndex, out var endVertex, cancellationToken) ||
            endVertex.Vertex != vertex.Vertex)
            return false;

        try
        {
            var begin = ReadSectorEdgeArm(GetEdge(beginEdge), beginTrim.IsReversed);
            var end = ReadSectorEdgeArm(GetEdge(endEdge), !endTrim.IsReversed);
            var support = face.NurbsForm;
            var beginUv = vertex.Parameters;
            var endUv = endVertex.Parameters;
            var domain = support.ActiveSurfaceBounds;
            var singularity = face.Plane is null ? support.ClassifySingularity(
                domain.U.Clamp(beginUv.X), domain.V.Clamp(beginUv.Y), FaceQueryTolerance / 2) : SurfaceSingularDirections.None;
            if (singularity is SurfaceSingularDirections.U or SurfaceSingularDirections.V)
            {
                beginUv = support.RefineSectorPoleParameter(beginUv, begin.Tangent, singularity, cancellationToken);
                endUv = support.RefineSectorPoleParameter(endUv, end.Tangent, singularity, cancellationToken);
            }

            var flat = support.IsFlatCorner(domain.U.Clamp(beginUv.X), domain.V.Clamp(beginUv.Y), Math.PI / 1_800_000);
            var beginPartials = ReadSectorPartials(face, beginUv);
            var endPartials = ReadSectorPartials(face, endUv);
            var a = flat ? ReadFlatCornerDirection(beginPartials, begin.Tangent, beginUv, face.Surface.ActiveSurfaceBounds) :
                ReadSectorDirection(beginPartials, begin.Tangent, singularity, ReadVertexUseEndpoint(face, beginTrim, 0)?.Tangent);
            var endHint = ReadVertexUseEndpoint(face, endTrim, 1)?.Tangent;
            var b = flat ? ReadFlatCornerDirection(beginPartials, end.Tangent, beginUv, face.Surface.ActiveSurfaceBounds) :
                ReadSectorDirection(endPartials, end.Tangent, singularity, endHint is { } hint ? new(-hint.X, -hint.Y) : null);
            var opposite = reversed != (face.Loops.IndexOf(loop) != 0);
            var angle = 0d;
            if (beginEdge == endEdge && index != previous)
                angle = Math.Tau;
            else if (opposite)
                b.TryGetCounterClockwiseAngleTo(a, out angle);
            else
                a.TryGetCounterClockwiseAngleTo(b, out angle);

            var seams = face.Plane is null ? ReadSectorSeams(support, beginUv, singularity) : SurfaceSeamDirections.None;
            var missing = SurfaceSeamDirections.None;
            if ((seams & SurfaceSeamDirections.U) != 0 && a.X * b.X < 0 &&
                IsTransverseToSeam(begin.Tangent, beginPartials.V) && IsTransverseToSeam(end.Tangent, endPartials.V))
                missing |= SurfaceSeamDirections.U;
            if ((seams & SurfaceSeamDirections.V) != 0 && a.Y * b.Y < 0 &&
                IsTransverseToSeam(begin.Tangent, beginPartials.U) && IsTransverseToSeam(end.Tangent, endPartials.U))
                missing |= SurfaceSeamDirections.V;

            sector = new(vertex.Vertex, new(beginEdge, index, begin.Parameter, beginUv, a),
                new(endEdge, previous, end.Parameter, endUv, b), angle, seams, missing, singularity != SurfaceSingularDirections.None);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static (double Parameter, Vector3d Tangent) ReadSectorEdgeArm(BrepEdge edge, bool startsAtMaximum)
    {
        var parameter = startsAtMaximum ? edge.Interval.Max : edge.Interval.Min;
        var side = startsAtMaximum ? SplineKnotSide.Left : SplineKnotSide.Right;
        var (_, tangent) = ReadFirstCurveDerivative(edge.Curve, parameter, side);
        if (tangent.Length < 1e-12)
            TryReadBoundaryTangent(edge, parameter, edge.Curve.EvaluateJet(parameter, side), out tangent);
        return (parameter, startsAtMaximum ? tangent.Scale(-1) : tangent);
    }

    private static (Vector3d U, Vector3d V) ReadSectorPartials(BrepFace face, Point2d uv)
    {
        const SplineKnotSide left = SplineKnotSide.Left;
        if (face.Plane is { } plane)
            return (plane.AxisU, plane.AxisV);
        var surface = face.NurbsForm;
        var domain = surface.ActiveSurfaceBounds;
        var u = domain.U.Clamp(uv.X);
        var v = domain.V.Clamp(uv.Y);
        var (_, du, dv) = face.ProceduralBlend is { } blend && blend.Domain.Contains(new(u, v))
            ? blend.EvaluateWithDerivatives(u, v, left) : surface.EvaluateWithDerivatives(u, v, left, left);
        return (du, dv);
    }

    private static Vector2d ReadSectorDirection((Vector3d U, Vector3d V) partials, Vector3d direction,
        SurfaceSingularDirections singularity, Vector2d? trimDirection)
    {
        if (SurfaceParameterDirections.TryResolveParameterDirection(partials.U, partials.V, direction, out var uv) &&
            uv.TryUnitize(out var unit))
            return unit;
        if (singularity == SurfaceSingularDirections.U && partials.V.TryNormalizeDirection(out var v))
            return new(0, Math.Sign(direction.Dot(v)));
        if (singularity == SurfaceSingularDirections.V && partials.U.TryNormalizeDirection(out var u))
            return new(Math.Sign(direction.Dot(u)), 0);
        return trimDirection is { } authored && authored.TryUnitize(out unit) ? unit : default;
    }

    private static Vector2d ReadFlatCornerDirection((Vector3d U, Vector3d V) partials, Vector3d tangent, Point2d uv,
        Bounds2d chart)
    {
        if (!tangent.TryNormalizeDirection(out var direction))
            return default;
        var signU = uv.X > chart.Midpoint.X ? -1 : 1;
        var signV = uv.Y > chart.Midpoint.Y ? -1 : 1;
        var angularLimit = Math.Cos(Math.PI / 1_800_000);
        if (partials.V.TryNormalizeDirection(out var v) && signV * direction.Dot(v) > angularLimit)
            return new(0, signV);
        return partials.U.TryNormalizeDirection(out var u) && signU * direction.Dot(u) > angularLimit ? new(signU, 0) : default;
    }

    private static bool IsTransverseToSeam(Vector3d tangent, Vector3d seam) =>
        tangent.TryNormalizeDirection(out var a) && seam.TryNormalizeDirection(out var b) &&
        Math.Abs(a.Dot(b)) < Math.Cos(Math.PI / 360);

    private SurfaceSeamDirections ReadSectorSeams(BSplineSurface support, Point2d uv, SurfaceSingularDirections singularity)
    {
        var seams = support.FindSeam(uv).Directions;
        if (singularity == SurfaceSingularDirections.None)
            return seams;

        // A collapsed parameter line can meet a closed seam at the same spatial pole even when
        // the tangent-guided representative of the arm is in the middle of the parameter range.
        var domain = support.ActiveSurfaceBounds;
        var u = domain.U.Clamp(uv.X);
        var v = domain.V.Clamp(uv.Y);
        var position = support.Evaluate(u, v);
        if ((singularity & SurfaceSingularDirections.U) != 0 && (seams & SurfaceSeamDirections.U) == 0 &&
            position.OffsetFrom(support.Evaluate(domain.Min.X, v)).Length <= Tolerance && support.IsClosed(SurfaceParameterAxis.U))
            seams |= SurfaceSeamDirections.U;
        if ((singularity & SurfaceSingularDirections.V) != 0 && (seams & SurfaceSeamDirections.V) == 0 &&
            position.OffsetFrom(support.Evaluate(u, domain.Min.Y)).Length <= Tolerance && support.IsClosed(SurfaceParameterAxis.V))
            seams |= SurfaceSeamDirections.V;
        return seams;
    }
}
