// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p1.rs::calc_edge_ccw_edge_gap and start_point_uv_loop_gap, and heal/gap.rs::EdgeEdgeGap.

namespace TedToolkit.Geometry;

/// <summary>The two spatial endpoints of a potentially open corner along an oriented face loop.</summary>
/// <param name="EndPoint">The end of the selected trim in traversal order.</param>
/// <param name="NextStartPoint">The start of the following trim in traversal order.</param>
/// <param name="EndParameter">The selected endpoint's spatial-curve parameter, or null for a vertex trim.</param>
/// <param name="NextStartParameter">The next endpoint's spatial-curve parameter, or null for a vertex trim.</param>
public readonly record struct BrepLoopEndGap(Point3d EndPoint, Point3d NextStartPoint, double? EndParameter, double? NextStartParameter)
{
    /// <summary>Gets the separation in model units.</summary>
    public double Distance => NextStartPoint.OffsetFrom(EndPoint).Length;
}

/// <summary>The two UV witnesses at the beginning of a trim in an oriented face loop.</summary>
/// <param name="Start">The selected trim's starting UV point.</param>
/// <param name="PreviousEnd">The preceding trim's ending UV point.</param>
/// <param name="IsProjected">Whether the witnesses came from projection of their spatial endpoints.</param>
public readonly record struct BrepLoopStartUvGap(Point2d Start, Point2d PreviousEnd, bool IsProjected)
{
    /// <summary>Gets the separation in the original UV chart.</summary>
    public double Distance => Start.DistanceTo(PreviousEnd);
}

public sealed partial class Brep
{
    /// <summary>Measures the spatial separation from a trim's end to the following trim's start.</summary>
    /// <param name="faceUse">The face and its side determining the direction around the loop.</param>
    /// <param name="loop">A loop of the face.</param>
    /// <param name="trimIndex">The zero-based index in that side's traversal order.</param>
    /// <returns>The evaluated points and original curve parameters for this corner, including the last-to-first corner.</returns>
    /// <remarks>Spatial trims use their edge intervals. A singular trim contributes its vertex point.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or traversal index is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public BrepLoopEndGap GetLoopEndGap(BrepFaceUse faceUse, BrepLoopId loop, int trimIndex)
    {
        var boundary = RequireGapLoop(faceUse, loop, trimIndex);
        var nextIndex = trimIndex == boundary.TrimCount - 1 ? 0 : trimIndex + 1;
        var end = ReadLoopGapEndpoint(ReadDirectedLoopTrim(boundary, trimIndex, faceUse.IsReversed), atStart: false);
        var start = ReadLoopGapEndpoint(ReadDirectedLoopTrim(boundary, nextIndex, faceUse.IsReversed), atStart: true);
        if (!double.IsFinite(end.Point.OffsetFrom(start.Point).Length))
            throw new ArithmeticException("The loop gap exceeds double precision.");
        return new(end.Point, start.Point, end.Parameter, start.Parameter);
    }

    /// <summary>Measures the UV separation between a trim's start and the preceding trim's end.</summary>
    /// <param name="faceUse">The face and its side determining the direction around the loop.</param>
    /// <param name="loop">A loop of the face.</param>
    /// <param name="trimIndex">The zero-based index in that side's traversal order.</param>
    /// <param name="gap">The witnesses in the same face chart on success.</param>
    /// <returns>True when both endpoints can be located in the parameter chart.</returns>
    /// <remarks>When both UV trims exist their endpoints are used without folding periodic parameters. Otherwise both spatial
    /// endpoints are projected onto the original support, favoring the first projection's chart at a tied second projection.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or traversal index is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public bool TryGetLoopStartUvGap(BrepFaceUse faceUse, BrepLoopId loop, int trimIndex, out BrepLoopStartUvGap gap)
    {
        var boundary = RequireGapLoop(faceUse, loop, trimIndex);
        var previousIndex = trimIndex == 0 ? boundary.TrimCount - 1 : trimIndex - 1;
        var start = ReadDirectedLoopTrim(boundary, trimIndex, faceUse.IsReversed);
        var end = ReadDirectedLoopTrim(boundary, previousIndex, faceUse.IsReversed);
        gap = default;
        if (start.ParameterCurve is not null && end.ParameterCurve is not null)
        {
            gap = new(EvaluateParameterTrim(start, 0), EvaluateParameterTrim(end, 1), IsProjected: false);
        }
        else
        {
            var face = GetFace(faceUse.Face);
            if (face.ProceduralBlend is not null ||
                !TryProject(ReadLoopGapEndpoint(start, atStart: true).Point, face, null, out var first) ||
                !TryProject(ReadLoopGapEndpoint(end, atStart: false).Point, face, first.Parameters, out var second))
                return false;
            gap = new(first.Parameters, second.Parameters, IsProjected: true);
        }
        if (!double.IsFinite(gap.Distance))
            throw new ArithmeticException("The UV loop gap exceeds double precision.");
        return true;
    }

    private BrepLoop RequireGapLoop(BrepFaceUse faceUse, BrepLoopId loop, int trimIndex)
    {
        if (!RequireFaceForQuery(faceUse.Face).Loops.Contains(loop))
            throw new ArgumentException("The loop belongs to a different face.", nameof(loop));
        var boundary = GetLoop(loop);
        if ((uint)trimIndex >= boundary.TrimCount)
            throw new ArgumentOutOfRangeException(nameof(trimIndex));
        return boundary;
    }

    private (Point3d Point, double? Parameter) ReadLoopGapEndpoint(BrepTrim trim, bool atStart)
    {
        if (trim.Edge is not { } id)
            return (GetVertex(trim.SingularVertex!.Value).Point, null);
        var edge = GetEdge(id);
        var minimum = atStart != trim.IsReversed;
        var parameter = minimum ? edge.Interval.Min : edge.Interval.Max;
        return (edge.Curve.Evaluate(parameter, minimum ? SplineKnotSide.Right : SplineKnotSide.Left), parameter);
    }

    private static bool TryProject(Point3d point, BrepFace face, Point2d? preferred, out SurfacePointDrop drop) =>
        face.Plane is { } plane
            ? plane.TryDropPoint(point, out drop, face.NurbsForm.ActiveSurfaceBounds)
            : face.NurbsForm.TryDropPoint(point, out drop, preferredParameters: preferred);
}
