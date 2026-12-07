// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ssi/src/taylor.rs::ray and polish.

namespace TedToolkit.Geometry;

/// <summary>A Newton solution on an infinite line and a Bézier spline cell or its continuation.</summary>
/// <param name="Parameters">The recovered original spline parameters.</param>
/// <param name="LineParameter">The recovered parameter of the supplied line.</param>
/// <param name="Point">The point evaluated on the continued cell.</param>
public readonly record struct SplineCellLineHit(Point2d Parameters, double LineParameter, Point3d Point);

public readonly partial record struct SplineIntersectionBezierPiece
{
    /// <summary>Finds a local meeting of an infinite line and this cell by using a starting witness.</summary>
    /// <param name="line">The line in its own parameterization. Its direction must be finite and nonzero.</param>
    /// <param name="hit">The parameters and point on success.</param>
    /// <param name="seed">A starting UV in the original chart, or null to start at the cell midpoint.</param>
    /// <param name="lineSeed">A finite starting parameter of the line.</param>
    /// <returns>True when Newton resolves the meeting. The cell's polynomial is continued beyond its edges.</returns>
    /// <exception cref="ArgumentException">The line or a supplied seed is invalid.</exception>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    public bool TryIntersectLineFromSeed(Line3d line, out SplineCellLineHit hit, Point2d? seed = null, double lineSeed = 0)
    {
        if (!line.Origin.IsFinite || !line.Direction.TryNormalizeDirection(out _))
            throw new ArgumentException("The line must have a finite origin and nonzero direction.", nameof(line));
        if (seed is { IsFinite: false })
            throw new ArgumentException("The UV seed must be finite.", nameof(seed));
        if (!double.IsFinite(lineSeed))
            throw new ArgumentException("The starting line parameter must be finite.", nameof(lineSeed));
        var cell = ReadBezierCell();
        return SurfaceIntersections.TryIntersectContinuedCell(cell, line, seed ?? cell.ActiveSurfaceBounds.Midpoint, lineSeed, out hit);
    }

    /// <summary>Refines the first cell's intersection parameters using separation along a fixed direction.</summary>
    /// <param name="other">The other spline cell.</param>
    /// <param name="parameters">A finite estimate in the first cell's original parameters.</param>
    /// <param name="direction">The finite nonzero line direction used to measure separation.</param>
    /// <returns>The refined estimate, or the original parameters if a step exceeds one ten-thousandth of either cell interval.</returns>
    /// <remarks>The estimate can retain residual error when the directional solve becomes singular.</remarks>
    /// <exception cref="ArgumentException">The parameters or direction are invalid.</exception>
    /// <exception cref="InvalidOperationException">Either piece does not hold a clamped Bézier cell.</exception>
    public Point2d RefineIntersectionParameters(SplineIntersectionBezierPiece other, Point2d parameters, Vector3d direction)
    {
        if (!parameters.IsFinite)
            throw new ArgumentException("The estimated parameters must be finite.", nameof(parameters));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The direction must be finite and nonzero.", nameof(direction));
        return SurfaceIntersections.RefineDirectionalIntersection(ReadBezierCell(), other.ReadBezierCell(), unit, parameters);
    }
}

public static partial class SurfaceIntersections
{
    internal static bool TryIntersectContinuedCell(BSplineSurface surface, Line3d line, Point2d uv, double distance,
        out SplineCellLineHit hit)
    {
        hit = default;
        var bounds = surface.ActiveSurfaceBounds;
        const double epsilon = 2.220446049250313e-16;
        for (var i = 0; i < 50; i++)
        {
            if (!TryReadTraceJet(surface, uv, allowContinuation: true, out var sample, requireNormal: false))
                return false;
            var onLine = line.Evaluate(distance);
            var r = sample.Point.OffsetFrom(onLine);
            if (!TrySolveDirectionalColumns(sample.U.Scale(-bounds.Width), sample.V.Scale(-bounds.Height), line.Direction, r, out var step))
                return false;
            uv = new(uv.X + step.X * bounds.Width, uv.Y + step.Y * bounds.Height);
            distance += step.Z;
            if (!uv.IsFinite || !double.IsFinite(distance))
                return false;
            var scale = Math.Max(surface.ControlPoints[0].OffsetFrom(sample.Point).MaximumMagnitude,
                Math.Max(sample.Point.OffsetFrom(default).MaximumMagnitude, onLine.OffsetFrom(default).MaximumMagnitude));
            var precision = 8 * epsilon * scale;
            var modelStep = sample.U.Length * bounds.Width * Math.Abs(step.X) +
                sample.V.Length * bounds.Height * Math.Abs(step.Y) + line.Direction.Length * Math.Abs(step.Z);
            // Narrow cells can resolve the ray in model coordinates while the unit UV step still alternates.
            if (!(step.Length <= 1e-15 * (1 + Math.Abs(distance))) && !(modelStep <= precision && r.Length <= precision))
                continue;
            if (!TryReadTraceJet(surface, uv, allowContinuation: true, out var result, requireNormal: false))
                return false;
            var pointOnLine = line.Evaluate(distance);
            var magnitude = Math.Max(surface.ControlPoints[0].OffsetFrom(result.Point).MaximumMagnitude,
                Math.Max(result.Point.OffsetFrom(default).MaximumMagnitude, pointOnLine.OffsetFrom(default).MaximumMagnitude));
            if (!(result.Point.OffsetFrom(pointOnLine).Length <= 64 * epsilon * magnitude))
                return false;
            hit = new(uv, distance, result.Point);
            return true;
        }
        return false;
    }

    internal static Point2d RefineDirectionalIntersection(BSplineSurface first, BSplineSurface second,
        Vector3d direction, Point2d original)
    {
        var firstDomain = first.ActiveSurfaceBounds;
        var secondDomain = second.ActiveSurfaceBounds;
        var uv = original;
        var parameters = secondDomain.Midpoint;
        var distance = 0d;
        for (var i = 0; i < 8; i++)
        {
            if (!TryReadTraceJet(first, uv, allowContinuation: true, out var a, requireNormal: false) ||
                !TryIntersectContinuedCell(second, new(a.Point, direction), parameters, distance, out var meeting) ||
                !TryReadTraceJet(second, meeting.Parameters, allowContinuation: true, out var b, requireNormal: false))
                break;
            (parameters, distance) = (meeting.Parameters, meeting.LineParameter);
            var u = b.U.Scale(secondDomain.Width);
            var v = b.V.Scale(secondDomain.Height);
            var n = direction.Scale(-1);
            if (distance == 0 ||
                !TrySolveDirectionalColumns(u, v, n, a.U.Scale(firstDomain.Width), out var alongU) ||
                !TrySolveDirectionalColumns(u, v, n, a.V.Scale(firstDomain.Height), out var alongV))
                break;
            var magnitude = double.Hypot(alongU.Z, alongV.Z);
            if (!(magnitude > 0 && double.IsFinite(magnitude)))
                break;
            var ds = distance / magnitude * (alongU.Z / magnitude);
            var dt = distance / magnitude * (alongV.Z / magnitude);
            uv = new(uv.X - ds * firstDomain.Width, uv.Y - dt * firstDomain.Height);
            if (!uv.IsFinite || Math.Abs(uv.X - original.X) > 1e-4 * firstDomain.Width ||
                Math.Abs(uv.Y - original.Y) > 1e-4 * firstDomain.Height)
                return original;
            if (Math.Max(Math.Abs(ds), Math.Abs(dt)) <= 4 * (Math.BitIncrement(1d) - 1))
                break;
        }
        return uv;
    }

    private static bool TrySolveDirectionalColumns(Vector3d a, Vector3d b, Vector3d c, Vector3d rhs, out Vector3d result)
    {
        result = default;
        if (!a.TryGetLengthAndDirection(out var lengthA, out var unitA) ||
            !b.TryGetLengthAndDirection(out var lengthB, out var unitB) ||
            !c.TryGetLengthAndDirection(out var lengthC, out var unitC) || !double.IsFinite(lengthA) ||
            !double.IsFinite(lengthB) || !double.IsFinite(lengthC))
            return false;
        var normal = unitB.Cross(unitC);
        var det = unitA.Dot(normal);
        if (!(Math.Abs(det) > 1e-14))
            return false;
        result = new(rhs.Dot(normal) / det / lengthA, rhs.Dot(unitC.Cross(unitA)) / det / lengthB,
            rhs.Dot(unitA.Cross(unitB)) / det / lengthC);
        return result.IsFinite;
    }
}
