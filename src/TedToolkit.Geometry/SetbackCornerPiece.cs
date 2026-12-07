// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CornerPiece and winding in SolidCore's blend/blend_corner/piece.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using static TedToolkit.Geometry.SetbackBoundaryClearance;

namespace TedToolkit.Geometry;

internal enum SetbackPieceDecision { Clear, Blocked, Undecided }

internal sealed partial record SetbackPieceObstacle(RoundedSplineControl[][] Pieces, double Gap, Point3d[] Witnesses);

internal sealed class SetbackCornerPiece(SetbackFacePlane plane)
{
    private sealed record Side(HomogeneousPoint3d[] Space, RoundedSplineControl[] Plane, double PositionError, double PlaneError);
    private readonly List<Side> _sides = [];

    internal bool TryAdd(ReadOnlySpan<HomogeneousPoint3d> controls, double positionError = 0)
    {
        if (controls.Length < 2 || !(positionError >= 0 && double.IsFinite(positionError)) ||
            !TryProject(Enclose(controls), out _, out _) || !plane.TryProjectBezier(controls, out var chart))
            return false;
        var projected = EncloseChart(chart.ControlPoints);
        var error = MapRounding(controls, chart.ControlPoints);
        if (!double.IsFinite(error) || !TryProject(projected, out _, out _))
            return false;
        _sides.Add(new(controls.ToArray(), projected, positionError, error));
        return true;
    }

    internal bool TryAddSpan(RoundedSplineControl[] enclosed, bool reverse, double positionError)
    {
        var controls = new HomogeneousPoint3d[enclosed.Length];
        var leastWeight = double.PositiveInfinity;
        var numeratorError = 0d;
        var weightError = 0d;
        var reach = 0d;
        for (var i = 0; i < enclosed.Length; i++)
        {
            var exact = enclosed[reverse ? enclosed.Length - 1 - i : i];
            if (!(exact.Weight.Low > 0))
                return false;
            var center = new Vector3d(Mid(exact.X), Mid(exact.Y), Mid(exact.Z));
            var weight = Mid(exact.Weight);
            if (!center.IsFinite || !double.IsFinite(weight))
                return false;
            controls[i] = new(center, weight);
            leastWeight = Math.Min(leastWeight, exact.Weight.Low);
            var error = (Interval)(exact.X - center.X).Magnitude + (exact.Y - center.Y).Magnitude +
                (exact.Z - center.Z).Magnitude;
            numeratorError = Math.Max(numeratorError, error.High);
            weightError = Math.Max(weightError, (exact.Weight - weight).Magnitude);
            reach = Math.Max(reach, BSplineSurface.ReadDistanceLength(
                ((Interval)center.X / weight, (Interval)center.Y / weight, (Interval)center.Z / weight)).High);
        }
        // The Bézier basis is nonnegative and sums to one. Bound the error
        // after division, including the change in the rational basis weights.
        var gap = (Interval)positionError + ((Interval)numeratorError + (Interval)reach * weightError) / leastWeight;
        return TryAdd(controls, gap.High);

        static double Mid(Interval interval) => double.Lerp(interval.Low, interval.High, .5);
    }

    internal SetbackPieceDecision Decide(ReadOnlySpan<SetbackPieceObstacle> obstacles, CancellationToken cancellationToken = default) =>
        Decide(obstacles, out _, cancellationToken);

    internal SetbackPieceDecision Decide(ReadOnlySpan<SetbackPieceObstacle> obstacles, out int rejected,
        CancellationToken cancellationToken = default)
    {
        rejected = -1;
        if (_sides.Count < 2)
            return SetbackPieceDecision.Undecided;
        for (var index = 0; index < obstacles.Length; index++)
        {
            var obstacle = obstacles[index];
            rejected = index;
            cancellationToken.ThrowIfCancellationRequested();
            if (obstacle.Pieces.Length == 0 || !(obstacle.Gap >= 0 && double.IsFinite(obstacle.Gap)))
                return SetbackPieceDecision.Undecided;
            for (var i = 0; i < _sides.Count; i++)
            {
                var side = _sides[i];
                if (!IsClear(side.Space, obstacle.Pieces, ((Interval)obstacle.Gap + side.PositionError).High, cancellationToken))
                    return SetbackPieceDecision.Undecided;
                var next = _sides[(i + 1) % _sides.Count];
                if (side.Space[^1] == next.Space[0])
                    continue;
                if (!side.Space[^1].TryGetCartesianPoint(out var a) || !next.Space[0].TryGetCartesianPoint(out var b))
                    return SetbackPieceDecision.Undecided;
                if (a == b)
                    continue;
                var gap = (Interval)obstacle.Gap + Math.Max(side.PositionError, next.PositionError) +
                    BSplineSurface.ReadDistanceLength(((Interval)b.X - a.X, (Interval)b.Y - a.Y, (Interval)b.Z - a.Z));
                if (!IsClear([HomogeneousPoint3d.FromCartesian(a), HomogeneousPoint3d.FromCartesian(b)],
                        obstacle.Pieces, gap.High, cancellationToken))
                    return SetbackPieceDecision.Undecided;
            }

            var inside = ReadWitness(obstacle.Witnesses, cancellationToken);
            if (!inside.HasValue)
                return SetbackPieceDecision.Undecided;
            if (inside.Value)
                return SetbackPieceDecision.Blocked;
        }
        rejected = -1;
        return SetbackPieceDecision.Clear;
    }

    private bool? ReadWitness(ReadOnlySpan<Point3d> candidates, CancellationToken cancellationToken)
    {
        foreach (var point in candidates)
        {
            HomogeneousPoint3d[] space = [new(point.OffsetFrom(default), 1)];
            if (plane.TryProjectBezier(space, out var chart) &&
                TryProject(EncloseChart(chart.ControlPoints), out _, out var projected))
                return Winding(projected, MapRounding(space, chart.ControlPoints), cancellationToken);
        }
        return null;
    }

    private bool? Winding(EnclosedPoint point, double error, CancellationToken cancellationToken)
    {
        if (!double.IsFinite(error))
            return null;
        var pending = new Stack<(RoundedSplineControl[] Controls, int Depth, double Error)>();
        for (var i = 0; i < _sides.Count; i++)
        {
            var side = _sides[i];
            var next = _sides[(i + 1) % _sides.Count];
            pending.Push((side.Plane, MaximumDepth, side.PlaneError));
            var a = side.Plane[^1];
            var b = next.Plane[0];
            if (a != b)
                pending.Push(([a, b], MaximumDepth, Math.Max(side.PlaneError, next.PlaneError)));
        }

        var angle = 0d;
        for (var tried = 0; pending.TryPop(out var arc); tried++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (tried == MaximumPairs || !TryProject(arc.Controls, out var hull, out _))
                return null;
            var a = hull[0].Midpoint.Subtract(point.Midpoint);
            var b = hull[^1].Midpoint.Subtract(point.Midpoint);
            var direction = a.Add(b);
            var length = (Interval)Math.Abs(direction.X) + Math.Abs(direction.Y);
            var required = ((Interval)arc.Error + error) * length;
            if (length.Low > 0 && hull.All(vertex => (vertex.Dot(direction) - point.Dot(direction)).Low > required.High))
            {
                // The whole arc is in an open half-plane about the witness, so
                // it contributes the same turn as its end chord.
                angle += Math.Atan2(a.X * b.Y - a.Y * b.X, a.Dot(b));
                continue;
            }
            if (arc.Depth == 0)
                return null;
            var (left, right) = Split(arc.Controls);
            pending.Push((right, arc.Depth - 1, arc.Error));
            pending.Push((left, arc.Depth - 1, arc.Error));
        }

        var turns = angle / Math.Tau;
        var whole = Math.Round(turns);
        return Math.Abs(turns - whole) < .25 ? whole != 0 : null;
    }

    private double MapRounding(ReadOnlySpan<HomogeneousPoint3d> space, ReadOnlySpan<HomogeneousPoint2d> chart)
    {
        var size = 0d;
        var weight = 0d;
        foreach (var control in space)
        {
            if (!(control.Weight > 0))
                return double.PositiveInfinity;
            size = Math.Max(size, control.Numerator.MaximumMagnitude / control.Weight);
            weight = Math.Max(weight, control.Weight);
        }
        size = (size + plane.Frame.Origin.MaximumMagnitude + Math.Abs(plane.Radius)) * (1 + Math.Abs(plane.Slope));
        var reach = 0d;
        var least = double.PositiveInfinity;
        foreach (var control in chart)
        {
            reach = Math.Max(reach, Math.Max(Math.Abs(control.Numerator.X), Math.Abs(control.Numerator.Y)) / control.Weight);
            least = Math.Min(least, control.Weight);
        }
        var quadratic = plane.Kind is SetbackFaceKind.Cylinder or SetbackFaceKind.Cone;
        least /= quadratic ? weight * weight : weight;
        var operations = 32d + 4d * space.Length + (double)MaximumDepth * (chart.Length - 1);
        var shrink = 1 - RoundingFactor(operations);
        return least > 0 && shrink > 0
            ? 3 * RoundingFactor(operations + 2) * size * (1 + reach) / (least * shrink)
            : double.PositiveInfinity;
    }

    private static RoundedSplineControl[] EncloseChart(ReadOnlySpan<HomogeneousPoint2d> controls)
    {
        var result = new RoundedSplineControl[controls.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = new(controls[i].Numerator.X, controls[i].Numerator.Y, 0, controls[i].Weight);
        return result;
    }
}
