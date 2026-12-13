// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts projection and curve picking in solidcore/src/eval/forms_view_queries.rs.

using System.Numerics;

namespace TedToolkit.Geometry;

/// <summary>World-to-clip transform and the screen rectangle used to pick a displayed Form.</summary>
/// <param name="WorldToClip">The homogeneous world-to-clip transform.</param>
/// <param name="Origin">The left and top of the screen rectangle, in display points.</param>
/// <param name="Size">The width and height of the screen rectangle, in display points.</param>
public readonly record struct FormViewportProjection(Transform3d WorldToClip, Vector2 Origin, Vector2 Size)
{
    /// <summary>Projects a finite front-of-camera point to screen coordinates.</summary>
    public bool TryProject(Point3d point, out Vector2 pixel) => ClipToScreen(Clip(point), out pixel);

    internal (double X, double Y, double W) Clip(Point3d point)
    {
        Span<double> matrix = stackalloc double[16];
        WorldToClip.CopyRowVectorMatrixTo(matrix);
        return (Apply(0, point, matrix), Apply(1, point, matrix), Apply(3, point, matrix));

        static double Apply(int i, Point3d point, ReadOnlySpan<double> matrix) =>
            matrix[i] * point.X + matrix[4 + i] * point.Y + matrix[8 + i] * point.Z + matrix[12 + i];
    }

    internal bool ClipToScreen((double X, double Y, double W) clip, out Vector2 pixel)
    {
        pixel = default;
        if (!double.IsFinite(clip.W) || clip.W <= 1e-9)
            return false;
        var screen = new Vector2(Origin.X + (float)((clip.X / clip.W + 1) * .5 * Size.X),
            Origin.Y + (float)((1 - clip.Y / clip.W) * .5 * Size.Y));
        if (!float.IsFinite(screen.X) || !float.IsFinite(screen.Y))
            return false;
        pixel = screen;
        return true;
    }

    internal bool IsNear(Bounds3d bounds, Vector2 pixel, float radius)
    {
        var low = new Vector2(float.PositiveInfinity);
        var high = new Vector2(float.NegativeInfinity);
        var min = bounds.Min;
        var max = bounds.Max;
        for (var corner = 0; corner < 8; corner++)
        {
            var point = new Point3d((corner & 1) == 0 ? min.X : max.X,
                (corner & 2) == 0 ? min.Y : max.Y, (corner & 4) == 0 ? min.Z : max.Z);
            if (!TryProject(point, out var projected))
                return true; // An extent crossing the eye plane cannot be pruned.
            low = Vector2.Min(low, projected);
            high = Vector2.Max(high, projected);
        }
        return low.X - radius <= pixel.X && pixel.X <= high.X + radius &&
               low.Y - radius <= pixel.Y && pixel.Y <= high.Y + radius;
    }
}

/// <summary>A projected source point with its original curve fraction and squared screen distance.</summary>
public readonly record struct FormViewportCurveHit(float DistanceSquared, double Fraction, Point3d Point);

/// <summary>Geometric queries used to pick a displayed Form.</summary>
public static partial class FormViewportQueries
{
    /// <summary>Measures distance in display points.</summary>
    public static float PixelDistance(Vector2 a, Vector2 b)
    {
        var offset = a - b;
        return MathF.Sqrt(PixelComponent(offset, offset));
    }

    /// <summary>Calculates signed screen displacement along a screen vector.</summary>
    public static float PixelComponent(Vector2 displacement, Vector2 direction) =>
        displacement.X * direction.X + displacement.Y * direction.Y;

    /// <summary>Measures distance to a finite screen segment.</summary>
    public static float PixelSegmentDistance(Vector2 point, Vector2 start, Vector2 end)
    {
        var span = end - start;
        var fraction = Math.Clamp(PixelComponent(point - start, span) / float.MaxNumber(PixelComponent(span, span), 1e-6f), 0, 1);
        return PixelDistance(point, start + span * fraction);
    }

    /// <summary>Returns the angle of a displacement in the oriented basis of a manipulator ring.</summary>
    public static double RingAngle(Vector3d displacement, Vector3d x, Vector3d y) =>
        Math.Atan2(displacement.Dot(y), displacement.Dot(x));

    /// <summary>Finds the nearest screen point on a projected segment and its exact source fraction.</summary>
    public static FormViewportCurveHit? SegmentHit(FormViewportProjection projection, Vector2 pixel, Point3d start, Point3d end)
    {
        var startClip = projection.Clip(start);
        var endClip = projection.Clip(end);
        if (!projection.ClipToScreen(startClip, out var first) || !projection.ClipToScreen(endClip, out var last))
            return null;
        var span = last - first;
        var size = PixelComponent(span, span);
        var screenFraction = size > 1e-6f ? Math.Clamp(PixelComponent(pixel - first, span) / size, 0, 1) : 0;
        var offset = first + span * screenFraction - pixel;
        var distance = PixelComponent(offset, offset);

        // Screen interpolation mixes the endpoints with inverse clip weights.
        var t = (double)screenFraction;
        var weightedEnd = t * startClip.W;
        var fraction = weightedEnd / ((1 - t) * endClip.W + weightedEnd);
        var point = new Point3d(start.X * (1 - fraction) + end.X * fraction,
            start.Y * (1 - fraction) + end.Y * fraction, start.Z * (1 - fraction) + end.Z * fraction);
        return float.IsFinite(distance) && point.IsFinite ? new(distance, fraction, point) : null;
    }

    /// <summary>Finds projected local minima inside a screen radius, ordered by distance and then source fraction.</summary>
    public static IReadOnlyList<FormViewportCurveHit> CurveHits(FormViewportProjection projection, Vector2 pixel, float radius,
        Func<double, Point3d?> evaluate)
    {
        const int intervals = 64;
        const int refinementSteps = 24;
        Span<FormViewportCurveHit?> samples = stackalloc FormViewportCurveHit?[intervals + 1];
        for (var i = 0; i <= intervals; i++)
            samples[i] = Project((double)i / intervals);

        var hits = new List<FormViewportCurveHit>();
        for (var i = 0; i <= intervals; i++)
        {
            if (samples[i] is not { } sample)
                continue;
            if (i is 0 or intervals)
                Keep(sample);
            if ((i > 0 && samples[i - 1] is { } before && before.DistanceSquared <= sample.DistanceSquared) ||
                (i < intervals && samples[i + 1] is { } after && after.DistanceSquared < sample.DistanceSquared))
                continue;

            Keep(sample);
            var low = (double)Math.Max(i - 1, 0) / intervals;
            var high = (double)Math.Min(i + 1, intervals) / intervals;
            for (var step = 0; step < refinementSteps; step++)
            {
                var left = low + (high - low) / 3;
                var right = high - (high - low) / 3;
                if (Project(left) is not { } a || Project(right) is not { } b)
                    break;
                if (a.DistanceSquared <= b.DistanceSquared)
                    high = right;
                else
                    low = left;
            }
            if (Project((low + high) * .5) is { } refined)
                Keep(refined);
        }
        hits.Sort(static (a, b) =>
        {
            var order = a.DistanceSquared.CompareTo(b.DistanceSquared);
            return order != 0 ? order : a.Fraction.CompareTo(b.Fraction);
        });
        return hits;

        FormViewportCurveHit? Project(double fraction)
        {
            if (evaluate(fraction) is not { } point || !projection.TryProject(point, out var projected))
                return null;
            var delta = projected - pixel;
            var distance = PixelComponent(delta, delta);
            return float.IsFinite(distance) ? new(distance, fraction, point) : null;
        }

        void Keep(FormViewportCurveHit hit)
        {
            if (hit.DistanceSquared <= radius * radius)
                hits.Add(hit);
        }
    }
}
