// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts compute_loop_orientation and compute_loop_orientation_3d in topology/face/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>The winding direction of a loop in its face's UV chart.</summary>
public enum BrepLoopOrientation
{
    /// <summary>The area enclosure includes zero or the UV winding cannot be resolved.</summary>
    Undetermined,
    /// <summary>The loop bounds positive area in the UV chart.</summary>
    Counterclockwise,
    /// <summary>The loop bounds negative area or consists of one vertex treated as an inner loop.</summary>
    Clockwise,
}

public sealed partial class Brep
{
    /// <summary>Determines the orientation of a loop from its directed UV trims.</summary>
    /// <param name="face">The face carrying the loop and its UV chart.</param>
    /// <param name="loop">A loop of that face.</param>
    /// <param name="cancellationToken">Cancels trim processing and area refinement.</param>
    /// <returns>The certified UV orientation or an undetermined result for an unresolved signed area.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">The loop is absent from the face.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepLoopOrientation GetFaceLoopUvOrientation(BrepFaceId face, BrepLoopId loop, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        if (!entity.Loops.Contains(loop))
            throw new ArgumentException("The loop must belong to the specified face.", nameof(loop));
        return ReadLoopOrientation(GetLoop(loop), FaceUvRegion.ReadResolution(entity.Surface.ActiveSurfaceBounds), cancellationToken);
    }

    /// <summary>Determines the loop orientation, using spatial edges when a connected UV loop cannot decide it.</summary>
    public BrepLoopOrientation GetFaceLoopOrientation(BrepFaceId face, BrepLoopId loop, CancellationToken cancellationToken = default) =>
        GetFaceLoopOrientation(face, loop, out _, cancellationToken: cancellationToken);

    /// <summary>Determines the loop orientation and returns the UV bounds used by the decision.</summary>
    /// <param name="face">The face carrying the loop and its UV chart.</param>
    /// <param name="loop">A loop of that face.</param>
    /// <param name="uvBounds">The trim control bounds or the bounds of the projected samples. A periodic walk may extend outside the active chart.</param>
    /// <param name="useSpatialEdges">Whether to use the defining model-space edges directly.</param>
    /// <param name="cancellationToken">Cancels trim processing, projection, and area refinement.</param>
    /// <returns>The orientation or an undetermined result when the loop does not close in UV or the winding cannot be resolved.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="ArgumentException">The loop is absent from the face.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepLoopOrientation GetFaceLoopOrientation(BrepFaceId face, BrepLoopId loop, out Bounds2d uvBounds,
        bool useSpatialEdges = false, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        if (!entity.Loops.Contains(loop))
            throw new ArgumentException("The loop must belong to the specified face.", nameof(loop));
        var boundary = GetLoop(loop);
        uvBounds = default;
        if (boundary.Vertex.HasValue)
            return BrepLoopOrientation.Clockwise;
        if (!useSpatialEdges)
        {
            try
            {
                var uv = ReadLoopOrientation(boundary, FaceUvRegion.ReadResolution(entity.Surface.ActiveSurfaceBounds),
                    cancellationToken, requireConnected: true, out uvBounds);
                if (uv != BrepLoopOrientation.Undetermined)
                    return uv;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                // A missing UV representation leaves a spatial walk available.
            }
        }
        return new SpatialLoopOrientation(this, entity, boundary, cancellationToken).Read(out uvBounds);
    }

    private static BrepLoopOrientation ReadLoopOrientation(BrepLoop loop, double resolution, CancellationToken cancellationToken) =>
        ReadLoopOrientation(loop, resolution, cancellationToken, requireConnected: false, out _);

    private static BrepLoopOrientation ReadLoopOrientation(BrepLoop loop, double resolution, CancellationToken cancellationToken,
        bool requireConnected, out Bounds2d bounds)
    {
        bounds = default;
        if (loop.Vertex.HasValue)
            return BrepLoopOrientation.Clockwise;
        var segments = new (BSplineCurve Curve, bool Reversed)[loop.TrimCount];
        Point3d first = default;
        Point3d previous = default;
        for (var i = 0; i < segments.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), resolution);
            segments[i] = (spline, trim.IsReversed);
            if (requireConnected)
            {
                var low = spline.Evaluate(spline.DomainStart, SplineKnotSide.Right);
                var high = spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left);
                var start = trim.IsReversed ? high : low;
                if (i == 0)
                    first = start;
                else if (double.Hypot(start.X - previous.X, start.Y - previous.Y) > resolution * 8)
                    return BrepLoopOrientation.Undetermined;
                previous = trim.IsReversed ? low : high;
                foreach (var point in spline.ControlPoints)
                    bounds = bounds.Include(new(point.X, point.Y));
            }
        }
        if (requireConnected && double.Hypot(previous.X - first.X, previous.Y - first.Y) > resolution * 8)
            return BrepLoopOrientation.Undetermined;
        if (UvLoopArea.TryEnclose(segments, out var area, cancellationToken))
        {
            if (area.Low > 0)
                return BrepLoopOrientation.Counterclockwise;
            if (area.High < 0)
                return BrepLoopOrientation.Clockwise;
        }
        return BrepLoopOrientation.Undetermined;
    }
}
