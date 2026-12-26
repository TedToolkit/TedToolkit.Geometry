// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts compute_loop_orientation and compute_loop_orientation_3d in topology/face/p3.rs
// and bezier_hull_area_sign in mass/loop_area.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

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
        var sign = ReadBezierHullOrientation(segments, cancellationToken);
        if (sign != BrepLoopOrientation.Undetermined)
            return sign;
        if (UvLoopArea.TryEnclose(segments, out var area, cancellationToken))
        {
            if (area.Low > 0)
                return BrepLoopOrientation.Counterclockwise;
            if (area.High < 0)
                return BrepLoopOrientation.Clockwise;
        }
        return BrepLoopOrientation.Undetermined;
    }

    // The signed area of each arc closed by its chord is the integral of its winding
    // number over its hull. A line meets a degree-p arc at most p times and the chord
    // once, so the absolute winding is at most floor((p+1)/2). A bound containing
    // zero leaves the ordinary area enclosure in charge.
    internal static BrepLoopOrientation ReadBezierHullOrientation(
        ReadOnlySpan<(BSplineCurve Curve, bool Reversed)> segments, CancellationToken token = default)
    {
        token.ThrowIfCancellationRequested();
        if (segments.IsEmpty)
            return BrepLoopOrientation.Undetermined;
        var (initial, backwards) = segments[0];
        var origin = backwards ? initial.ControlPoints[^1] : initial.ControlPoints[0];
        var previous = origin;
        var polygon = default(Interval);
        var slack = default(Interval);
        foreach (var (curve, reversed) in segments)
        {
            token.ThrowIfCancellationRequested();
            // BSplineCurve stores finite Cartesian poles and enforces positive finite
            // weights. A clamped chain has p copies of each interior knot and one
            // common endpoint at each joint. Smooth spans need the ordinary proof.
            var degree = curve.Degree;
            var poles = curve.ControlPoints;
            var knots = curve.Knots;
            if (!curve.IsClamped || (poles.Length - 1) % degree != 0)
                return BrepLoopOrientation.Undetermined;
            for (var i = 0; i < poles.Length - 1; i += degree)
            {
                token.ThrowIfCancellationRequested();
                var k = i + degree;
                if (knots[k] >= knots[k + 1] || knots[i + 1] != knots[k])
                    return BrepLoopOrientation.Undetermined;
                var offset = reversed ? poles.Length - 1 - degree - i : i;
                var piece = poles.Slice(offset, degree + 1);
                var start = reversed ? piece[^1] : piece[0];
                var end = reversed ? piece[0] : piece[^1];
                polygon += Chord(previous, start) + Chord(start, end);
                previous = end;
                if (degree > 1)
                    slack += ReadHullBox(piece, token) * (double)((degree + 1) / 2);
                if (!polygon.IsFinite || !slack.IsFinite)
                    return BrepLoopOrientation.Undetermined;
            }
        }
        var area = polygon + Chord(previous, origin) + new Interval(-slack.High, slack.High);
        if (!area.IsFinite)
            return BrepLoopOrientation.Undetermined;
        if (area.Low > 0)
            return BrepLoopOrientation.Counterclockwise;
        return area.High < 0 ? BrepLoopOrientation.Clockwise : BrepLoopOrientation.Undetermined;

        // Integrate (x - x0) dy on each chord, including gaps between directed trims.
        Interval Chord(Point3d a, Point3d b) =>
            (((Interval)a.X - origin.X) + ((Interval)b.X - origin.X)) * ((Interval)b.Y - a.Y) * .5;
    }

    // The hull lies in both its XY box and its box projected along and across
    // the chord. The latter's unnormalized coordinates scale area by |d|².
    private static double ReadHullBox(ReadOnlySpan<Point3d> points, CancellationToken token)
    {
        var start = points[0];
        var dx = (Interval)points[^1].X - start.X;
        var dy = (Interval)points[^1].Y - start.Y;
        var squared = dx.Square() + dy.Square();
        var useChordBox = squared.IsFinite && squared.Low > 0;
        Interval x = start.X, y = start.Y;
        Interval along = default, across = default;
        foreach (var point in points)
        {
            token.ThrowIfCancellationRequested();
            x = x.Hull(point.X);
            y = y.Hull(point.Y);
            if (!useChordBox)
                continue;
            var u = (Interval)point.X - start.X;
            var v = (Interval)point.Y - start.Y;
            along = along.Hull(u * dx + v * dy);
            across = across.Hull(u * dy - v * dx);
        }
        var bound = (Spread(x) * Spread(y)).High;
        if (useChordBox)
            bound = Math.Min(bound, (Spread(along) * Spread(across) / squared).High);
        return bound;

        static Interval Spread(Interval hull) => (Interval)hull.High - hull.Low;
    }
}
