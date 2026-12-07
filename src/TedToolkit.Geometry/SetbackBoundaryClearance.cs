// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts clear_of and apart in SolidCore's blend/blend_corner/on_face.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static class SetbackBoundaryClearance
{
    internal const int MaximumDepth = 40;
    internal const int MaximumPairs = 4096;

    internal static double RoundingFactor(double operations)
    {
        var error = Math.ScaleB(operations, -53);
        return error / (1 - error);
    }

    internal static bool IsClear(ReadOnlySpan<HomogeneousPoint3d> boundary, IReadOnlyList<RoundedSplineControl[]> others,
        double gap, CancellationToken cancellationToken = default)
    {
        if (!(gap >= 0 && double.IsFinite(gap)) || boundary.IsEmpty || others.Count > MaximumPairs)
            return false;
        var first = Enclose(boundary);
        if (!TryProject(first, out _, out _))
            return false;
        var pending = new Stack<(RoundedSplineControl[] A, int ADepth, RoundedSplineControl[] B, int BDepth)>();
        foreach (var second in others)
            pending.Push((first, MaximumDepth, second, MaximumDepth));

        for (var count = 0; pending.TryPop(out var pair); count++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (count == MaximumPairs ||
                !TryProject(pair.A, out var a, out var aBounds) || !TryProject(pair.B, out var b, out var bBounds))
                return false;
            if (Separate(a, aBounds, b, bBounds, gap))
                continue;

            if (pair.ADepth > 0 && (pair.BDepth == 0 || aBounds.Width >= bBounds.Width))
            {
                var (left, right) = Split(pair.A);
                pending.Push((right, pair.ADepth - 1, pair.B, pair.BDepth));
                pending.Push((left, pair.ADepth - 1, pair.B, pair.BDepth));
            }
            else if (pair.BDepth > 0)
            {
                var (left, right) = Split(pair.B);
                pending.Push((pair.A, pair.ADepth, right, pair.BDepth - 1));
                pending.Push((pair.A, pair.ADepth, left, pair.BDepth - 1));
            }
            else
                return false;
        }
        return true;
    }

    internal static RoundedSplineControl[] Enclose(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var result = new RoundedSplineControl[controls.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var (point, weight) = controls[i];
            result[i] = new(point.X, point.Y, point.Z, weight);
        }
        return result;
    }

    internal static (RoundedSplineControl[] Left, RoundedSplineControl[] Right) Split(RoundedSplineControl[] controls) =>
        BSplineSurface.BisectControlGrid(controls, controls.Length - 1, 0, alongU: true);

    internal static bool TryProject(RoundedSplineControl[] controls, out EnclosedPoint[] projected, out EnclosedPoint bounds)
    {
        projected = new EnclosedPoint[controls.Length];
        bounds = default;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            if (!(control.Weight.Low > 0 && double.IsFinite(control.Weight.High)))
                return false;
            var point = new EnclosedPoint(control.X / control.Weight, control.Y / control.Weight, control.Z / control.Weight);
            if (!point.IsFinite)
                return false;
            projected[i] = point;
            bounds = i == 0 ? point : new(bounds.X.Hull(point.X), bounds.Y.Hull(point.Y), bounds.Z.Hull(point.Z));
        }
        return controls.Length > 0;
    }

    private static bool Separate(EnclosedPoint[] a, EnclosedPoint aBounds, EnclosedPoint[] b, EnclosedPoint bBounds, double gap)
    {
        if (BSplineSurface.ReadDistanceLength((BoxGap(aBounds.X, bBounds.X), BoxGap(aBounds.Y, bBounds.Y),
                BoxGap(aBounds.Z, bBounds.Z))).Low > gap)
            return true;

        var direction = Centroid(b).Subtract(Centroid(a));
        return Along(direction) || Along(Perpendicular(a)) || Along(Perpendicular(b));

        Vector3d Perpendicular(EnclosedPoint[] points)
        {
            var chord = points[^1].Midpoint.Subtract(points[0].Midpoint);
            return chord.TryNormalizeDirection(out var unit) ? direction.Subtract(unit.Scale(direction.Dot(unit))) : direction;
        }

        bool Along(Vector3d vector)
        {
            if (!vector.TryNormalizeDirection(out var unit))
                return false;
            var max = double.NegativeInfinity;
            var min = double.PositiveInfinity;
            foreach (var point in a)
                max = Math.Max(max, point.Dot(unit).High);
            foreach (var point in b)
                min = Math.Min(min, point.Dot(unit).Low);
            var projection = (Interval)min - max;
            var length = BSplineSurface.ReadDistanceLength((unit.X, unit.Y, unit.Z));
            return projection.Low > ((Interval)gap * length).High;
        }

        static double BoxGap(Interval a, Interval b) => Math.Max(0,
            Math.Max(((Interval)b.Low - a.High).Low, ((Interval)a.Low - b.High).Low));

        static Vector3d Centroid(EnclosedPoint[] points)
        {
            var sum = default(Vector3d);
            foreach (var point in points)
                sum = sum.Add(point.Midpoint.Divide(points.Length));
            return sum;
        }
    }

    internal readonly record struct EnclosedPoint(Interval X, Interval Y, Interval Z)
    {
        internal bool IsFinite => double.IsFinite(X.Magnitude) && double.IsFinite(Y.Magnitude) && double.IsFinite(Z.Magnitude);
        internal double Width => Math.Max(X.High - X.Low, Math.Max(Y.High - Y.Low, Z.High - Z.Low));
        internal Vector3d Midpoint => new(double.Lerp(X.Low, X.High, .5), double.Lerp(Y.Low, Y.High, .5), double.Lerp(Z.Low, Z.High, .5));
        internal Interval Dot(Vector3d direction) => X * direction.X + Y * direction.Y + Z * direction.Z;
    }
}
