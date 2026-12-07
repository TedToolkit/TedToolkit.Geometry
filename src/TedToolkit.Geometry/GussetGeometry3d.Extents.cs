// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts directional supports in SolidCore's prism/gusset.rs.

namespace TedToolkit.Geometry;

public static partial class GussetGeometry3d
{
    private const double ExtentTolerance = 1e-9;
    private const int ExtentDepth = 24;

    /// <summary>Gets the lower and upper support coordinates of an exact planar segment along a direction.</summary>
    /// <remarks>A positive-weight Bézier is recursively enclosed to 1e-9 model units. An unresolved extent returns false.</remarks>
    public static bool TryGetDirectionalExtent(PlanarProfileSegment segment, Vector2d direction, out double minimum, out double maximum)
    {
        minimum = maximum = default;
        if (segment is null || !double.IsFinite(direction.X) || !double.IsFinite(direction.Y))
            return false;
        var first = Project(segment.Start, direction);
        var last = Project(segment.End, direction);
        var low = Math.Min(first, last);
        var high = Math.Max(first, last);
        switch (segment)
        {
            case ProfileLine:
                break;
            case ProfileArc arc:
                var angle = Math.Atan2(direction.Y, direction.X);
                IncludeExtreme(arc, angle);
                IncludeExtreme(arc, angle + Math.PI);
                break;
            case ProfileConic or ProfileBezier:
                if (!TryGetBezierExtent(segment, direction, out var lower, out var upper))
                    return false;
                low = Math.Min(low, lower);
                high = Math.Max(high, upper);
                break;
            default:
                return false;
        }
        if (!(double.IsFinite(low) && double.IsFinite(high)))
            return false;
        minimum = low;
        maximum = high;
        return true;

        void IncludeExtreme(ProfileArc circle, double extreme)
        {
            var finish = circle.StartAngleRadians + circle.SweepRadians;
            var from = Math.Min(circle.StartAngleRadians, finish);
            var to = Math.Max(circle.StartAngleRadians, finish);
            var turns = Math.Ceiling((from - extreme) / Math.Tau);
            if (!(extreme + turns * Math.Tau <= to))
                return;
            var value = Project(circle.PointAtAngle(extreme), direction);
            low = Math.Min(low, value);
            high = Math.Max(high, value);
        }
    }

    private static bool TryGetSupportExtent(GussetSupport3d support, Vector3d direction, out double minimum, out double maximum)
    {
        minimum = maximum = default;
        var frames = support.Frames;
        var local = frames.ToSource.Transform(direction);
        var projection = new Vector2d(frames.Source.XAxis.Dot(local), frames.Source.YAxis.Dot(local));
        var shift = frames.ToAuthor.Transform(frames.Source.Origin).OffsetFrom(default).Dot(direction);
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var region in support.Regions)
        {
            if (!Accumulate(region.Outer))
                return false;
            if (!region.Holes.IsDefaultOrEmpty)
                foreach (var hole in region.Holes)
                    if (!Accumulate(hole))
                        return false;
        }
        minimum = low + shift;
        maximum = high + shift;
        return double.IsFinite(minimum) && double.IsFinite(maximum);

        bool Accumulate(PlanarProfileLoop loop)
        {
            foreach (var segment in loop.Segments)
            {
                if (!TryGetDirectionalExtent(segment, projection, out var from, out var to))
                    return false;
                low = Math.Min(low, from);
                high = Math.Max(high, to);
            }
            return true;
        }
    }

    private static bool TryGetBezierExtent(PlanarProfileSegment segment, Vector2d direction, out double low, out double high)
    {
        Span<ScalarControl> controls = stackalloc ScalarControl[10];
        int count;
        if (segment is ProfileConic conic)
        {
            count = 3;
            controls[0] = new(Project(conic.First, direction), 1);
            controls[1] = new(Project(conic.Apex, direction) * conic.Weight, conic.Weight);
            controls[2] = new(Project(conic.Last, direction), 1);
        }
        else
        {
            var bezier = (ProfileBezier)segment;
            count = bezier.Controls.Length;
            for (var i = 0; i < count; i++)
                controls[i] = new(Project(bezier.Controls[i], direction), 1);
        }
        return TryEnclose(controls[..count], ExtentDepth, out low, out high);
    }

    private static bool TryEnclose(ReadOnlySpan<ScalarControl> controls, int depth, out double minimum, out double maximum)
    {
        minimum = maximum = default;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var control in controls)
        {
            if (!(control.Weight > 0 && double.IsFinite(control.Weight) && double.IsFinite(control.Numerator)))
                return false;
            var value = control.Numerator / control.Weight;
            low = Math.Min(low, value);
            high = Math.Max(high, value);
        }
        var first = controls[0].Numerator / controls[0].Weight;
        var last = controls[^1].Numerator / controls[^1].Weight;
        var endMin = Math.Min(first, last);
        var endMax = Math.Max(first, last);
        if (low >= endMin - ExtentTolerance && high <= endMax + ExtentTolerance)
        {
            minimum = low;
            maximum = high;
            return true;
        }
        if (depth == 0)
            return false;

        Span<ScalarControl> work = stackalloc ScalarControl[10];
        Span<ScalarControl> left = stackalloc ScalarControl[10];
        Span<ScalarControl> right = stackalloc ScalarControl[10];
        controls.CopyTo(work);
        for (var remaining = controls.Length; remaining > 0; remaining--)
        {
            left[controls.Length - remaining] = work[0];
            right[remaining - 1] = work[remaining - 1];
            for (var i = 0; i < remaining - 1; i++)
                work[i] = work[i].Midpoint(work[i + 1]);
        }
        if (!TryEnclose(left[..controls.Length], depth - 1, out var firstLow, out var firstHigh) ||
            !TryEnclose(right[..controls.Length], depth - 1, out var secondLow, out var secondHigh))
            return false;
        minimum = Math.Min(firstLow, secondLow);
        maximum = Math.Max(firstHigh, secondHigh);
        return true;
    }

    private static double Project(Point2d point, Vector2d direction) => point.X * direction.X + point.Y * direction.Y;

    private readonly record struct ScalarControl(double Numerator, double Weight)
    {
        internal ScalarControl Midpoint(ScalarControl other) =>
            new((Numerator + other.Numerator) * .5, (Weight + other.Weight) * .5);
    }
}
