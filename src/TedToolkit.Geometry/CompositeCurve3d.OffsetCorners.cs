// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts sm_CreateCorner and its fallback in SmCompositeCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CompositeCurve3d
{
    private static void AddOffsetCorner((Point3d Point, Vector3d Derivative) first, (Point3d Point, Vector3d Derivative) second,
        Point3d vertex, CurveOffsetCorner corner, double distance, double tolerance,
        CurveOffsetProvenance provenance, List<CompositeOffsetPiece> result)
    {
        var count = result.Count;
        if (corner == CurveOffsetCorner.Fillet)
        {
            var fillet = CreateOffsetFillet(first, second.Point, vertex);
            if (fillet is not null && fillet.ApproximateLength(segmentCount: 3) >= tolerance)
            {
                result.Add(new(fillet, provenance with { Kind = CurveOffsetPieceKind.Fillet }));
                return;
            }
        }

        var closest = FindOffsetExtensionEnds(first, second, out var firstEnd, out var secondEnd);
        if (corner == CurveOffsetCorner.Chamfer && closest &&
            secondEnd.OffsetFrom(vertex).TryNormalizeDirection(out var diagonal) &&
            TryClipExtension(first.Point, firstEnd, vertex, diagonal, distance, tolerance, out var firstCut) &&
            TryClipExtension(second.Point, secondEnd, vertex, diagonal, distance, tolerance, out var secondCut))
        {
            AddLine(first.Point, firstCut, CurveOffsetPieceKind.IncomingExtension);
            AddLine(firstCut, secondCut, CurveOffsetPieceKind.Chamfer);
            AddLine(secondCut, second.Point, CurveOffsetPieceKind.OutgoingExtension);
        }
        else if (corner != CurveOffsetCorner.Fillet)
        {
            AddLine(first.Point, firstEnd, CurveOffsetPieceKind.IncomingExtension);
            AddLine(secondEnd, second.Point, CurveOffsetPieceKind.OutgoingExtension);
        }

        if (result.Count == count)
        {
            var fallback = closest
                ? new BSplineCurve(1, [first.Point, firstEnd.Midpoint(secondEnd), second.Point], [0, 0, .5, 1, 1])
                : new LineSegment3d(first.Point, second.Point).ToBSplineCurve();
            result.Add(new(fallback, provenance));
        }

        void AddLine(Point3d start, Point3d end, CurveOffsetPieceKind kind)
        {
            if (end.OffsetFrom(start).Length >= tolerance)
                result.Add(new(new LineSegment3d(start, end).ToBSplineCurve(), provenance with { Kind = kind }));
        }
    }

    private static bool FindOffsetExtensionEnds((Point3d Point, Vector3d Derivative) first,
        (Point3d Point, Vector3d Derivative) second, out Point3d firstEnd, out Point3d secondEnd)
    {
        firstEnd = first.Point;
        secondEnd = second.Point;
        var hasFirst = first.Derivative.TryNormalizeDirection(out var firstUnit);
        var hasSecond = second.Derivative.TryNormalizeDirection(out var secondUnit);
        var delta = second.Point.OffsetFrom(first.Point);
        if (hasFirst && hasSecond)
        {
            // Solve in coordinates relative to the joint to avoid cancellation in line-plane offsets.
            var firstLine = new Line3d(default, firstUnit);
            var secondLine = new Line3d(delta.AsPoint(), secondUnit);
            if (!firstLine.TryGetClosestParameters(secondLine, out var parameters))
                return false;
            firstEnd = first.Point.Along(firstUnit, parameters.FirstParameter);
            secondEnd = second.Point.Along(secondUnit, parameters.SecondParameter);
        }
        else if (hasFirst)
            firstEnd = first.Point.Along(firstUnit, delta.Dot(firstUnit));
        else if (hasSecond)
            secondEnd = second.Point.Along(secondUnit, -delta.Dot(secondUnit));
        if (!firstEnd.IsFinite || !secondEnd.IsFinite)
            throw new ArithmeticException("An offset extension endpoint exceeds the finite coordinate range.");
        return hasFirst && hasSecond;
    }

    private static BSplineCurve? CreateOffsetFillet((Point3d Point, Vector3d Derivative) first, Point3d second, Point3d vertex)
    {
        var start = first.Point.OffsetFrom(vertex);
        var end = second.OffsetFrom(vertex);
        if (!start.TryNormalizeDirection(out var radial) || !end.TryNormalizeDirection(out var target))
            return null;
        var cross = radial.Cross(target);
        var dot = radial.Dot(target);
        var angle = Math.Atan2(cross.Length, dot);
        if (angle == 0)
            return null;
        var transverse = cross.TryNormalizeDirection(out var axis) ? axis.Cross(radial) : first.Derivative;
        var radius = start.Length;
        if (!double.IsFinite(radius))
            throw new ArithmeticException("The offset fillet radius exceeds the finite coordinate range.");
        if (!Frame3d.TryCreate(vertex, radial, transverse, out var frame))
            return null;
        return new CircularArc3d(new Circle3d(frame, radius), 0, angle).ToBSplineCurve();
    }

    private static bool TryClipExtension(Point3d start, Point3d end, Point3d vertex, Vector3d diagonal,
        double distance, double tolerance, out Point3d clip)
    {
        clip = default;
        var extension = end.OffsetFrom(start);
        var denominator = extension.Dot(diagonal);
        if (denominator == 0 || !double.IsFinite(denominator))
            return false;
        var fraction = (distance - start.OffsetFrom(vertex).Dot(diagonal)) / denominator;
        var slack = tolerance / extension.Length;
        if (!(double.IsFinite(fraction) && fraction >= -slack && fraction <= 1 + slack))
            return false;
        clip = start.Along(extension, Math.Clamp(fraction, 0, 1));
        return clip.IsFinite;
    }
}
