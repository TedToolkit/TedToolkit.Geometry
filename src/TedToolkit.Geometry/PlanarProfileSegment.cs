// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Seg2 in SolidCore's prism/profile.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Represents a directed segment of a planar profile.</summary>
public abstract record PlanarProfileSegment
{
    /// <summary>The starting point of the segment.</summary>
    public abstract Point2d Start { get; }

    /// <summary>The final point of the segment.</summary>
    public abstract Point2d End { get; }

    /// <summary>Evaluates a point at a fraction of the segment's parameter interval.</summary>
    /// <param name="fraction">The line, angle, or Bézier parameter fraction.</param>
    /// <returns>The evaluated planar position.</returns>
    /// <exception cref="ArithmeticException">The evaluated point is outside the finite range.</exception>
    public Point2d Evaluate(double fraction)
    {
        var point = this switch
        {
            ProfileLine line => line.Start.Along(line.End.OffsetFrom(line.Start), fraction),
            ProfileArc arc => arc.PointAtAngle(arc.StartAngleRadians + arc.SweepRadians * fraction),
            _ => EvaluateBezier(BuildSpans()[0], fraction),
        };
        if (!(double.IsFinite(point.X) && double.IsFinite(point.Y)))
            throw new ArithmeticException("The evaluated profile point is not finite.");
        return point;
    }

    /// <summary>Returns the same segment in the opposite traversal direction.</summary>
    public abstract PlanarProfileSegment Reverse();

    /// <summary>Returns the ordered homogeneous Bézier spans of the segment.</summary>
    /// <returns>The nonempty spans. An arc is split into rational quadratics of at most a quarter turn.</returns>
    /// <exception cref="ArgumentException">The segment cannot be expressed within the profile degree or sweep limits.</exception>
    /// <exception cref="ArithmeticException">A weighted arc control with finite endpoints could not be represented within the finite range.</exception>
    public ImmutableArray<ImmutableArray<HomogeneousPoint2d>> GetBezierSpans()
    {
        var spans = BuildSpans();
        var result = ImmutableArray.CreateBuilder<ImmutableArray<HomogeneousPoint2d>>(spans.Length);
        foreach (var span in spans)
            result.Add(ImmutableArray.CreateRange(span));
        return result.MoveToImmutable();
    }

    internal abstract HomogeneousPoint2d[][] BuildSpans();

    internal static HomogeneousPoint2d Lift(Point2d p, double weight = 1) =>
        new(new(p.X * weight, p.Y * weight), weight);

    internal static Point2d Project(HomogeneousPoint2d point) =>
        new(point.Numerator.X / point.Weight, point.Numerator.Y / point.Weight);

    private static Point2d EvaluateBezier(HomogeneousPoint2d[] controls, double t)
    {
        for (var row = controls.Length - 1; row > 0; row--)
            for (var i = 0; i < row; i++)
            {
                var a = controls[i];
                var b = controls[i + 1];
                controls[i] = new(new(a.Numerator.X + (b.Numerator.X - a.Numerator.X) * t,
                    a.Numerator.Y + (b.Numerator.Y - a.Numerator.Y) * t), a.Weight + (b.Weight - a.Weight) * t);
            }
        return Project(controls[0]);
    }
}

/// <summary>Represents a straight segment between two planar profile points.</summary>
public sealed record ProfileLine : PlanarProfileSegment
{
    /// <summary>Creates the line from <paramref name="start"/> to <paramref name="end"/>.</summary>
    public ProfileLine(Point2d start, Point2d end) => (Start, End) = (start, end);

    /// <inheritdoc/>
    public override Point2d Start { get; }

    /// <inheritdoc/>
    public override Point2d End { get; }

    /// <inheritdoc/>
    public override PlanarProfileSegment Reverse() => new ProfileLine(End, Start);

    internal override HomogeneousPoint2d[][] BuildSpans() => [[Lift(Start), Lift(End)]];
}

/// <summary>Represents a circular arc traversed by a signed angular sweep.</summary>
/// <param name="Center">The planar circle center.</param>
/// <param name="Radius">The circle radius.</param>
/// <param name="StartAngleRadians">The starting angle about the center.</param>
/// <param name="SweepRadians">The signed change in angle, counterclockwise when positive.</param>
public sealed record ProfileArc(Point2d Center, double Radius, double StartAngleRadians, double SweepRadians) : PlanarProfileSegment
{
    /// <inheritdoc/>
    public override Point2d Start => PointAtAngle(StartAngleRadians);

    /// <inheritdoc/>
    public override Point2d End => PointAtAngle(StartAngleRadians + SweepRadians);

    /// <inheritdoc/>
    public override PlanarProfileSegment Reverse() =>
        this with { StartAngleRadians = StartAngleRadians + SweepRadians, SweepRadians = -SweepRadians };

    internal Point2d PointAtAngle(double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return Center.Along(new(cos, sin), Radius);
    }

    internal override HomogeneousPoint2d[][] BuildSpans()
    {
        if (!(Math.Abs(SweepRadians) <= 2 * Math.Tau && double.IsFinite(StartAngleRadians) &&
              double.IsFinite(Radius) && Radius > 0))
            throw new ArgumentException("A profile arc requires a positive finite radius and a sweep of at most two turns.");
        var count = Math.Max(1, (int)Math.Ceiling(Math.Abs(SweepRadians) / (Math.PI / 2)));
        var step = SweepRadians / count;
        var half = step * .5;
        var weight = Math.Cos(half);
        var spans = new HomogeneousPoint2d[count][];
        for (var i = 0; i < count; i++)
        {
            var a = StartAngleRadians + step * i;
            var (sin, cos) = Math.SinCos(a + half);
            var control = Center.Along(new(cos, sin), Radius / weight);
            var start = PointAtAngle(a);
            var end = PointAtAngle(a + step);
            var middle = Lift(control, weight);
            if (!double.IsFinite(middle.Numerator.MaximumMagnitude) && start.IsFinite && end.IsFinite)
            {
                var x = RecoverWeightedCoordinate(Center.X, weight, Radius, cos);
                var y = RecoverWeightedCoordinate(Center.Y, weight, Radius, sin);
                middle = new(new(x, y), weight);
            }
            spans[i] = [Lift(start), middle, Lift(end)];
        }
        return spans;
    }

    private static double RecoverWeightedCoordinate(double center, double weight, double radius, double direction)
    {
        // The Cartesian tangent control can overflow before weighting. Enclose the exact weighted sum of the stored terms.
        var offset = ((RoundedInterval)radius).TightMultiply(direction);
        var bounds = ((RoundedInterval)center).TightMultiply(weight).TightAdd(offset);
        var numerator = Math.FusedMultiplyAdd(weight, center, radius * direction);
        if (!bounds.IsFinite || !double.IsFinite(numerator))
            throw new ArithmeticException("The weighted arc control cannot be represented within the finite range.");
        return numerator;
    }
}

/// <summary>Represents a rational quadratic with endpoint weights of one and a weighted middle control.</summary>
/// <param name="First">The starting control.</param>
/// <param name="Apex">The middle control at the intersection of the endpoint tangents.</param>
/// <param name="Last">The final control.</param>
/// <param name="Weight">The middle control's weight.</param>
public sealed record ProfileConic(Point2d First, Point2d Apex, Point2d Last, double Weight) : PlanarProfileSegment
{
    /// <inheritdoc/>
    public override Point2d Start => First;

    /// <inheritdoc/>
    public override Point2d End => Last;

    /// <inheritdoc/>
    public override PlanarProfileSegment Reverse() => new ProfileConic(Last, Apex, First, Weight);

    internal override HomogeneousPoint2d[][] BuildSpans() => [[Lift(First), Lift(Apex, Weight), Lift(Last)]];
}

/// <summary>Represents a polynomial Bézier segment, including cubic profiles.</summary>
public sealed record ProfileBezier : PlanarProfileSegment
{
    /// <summary>Creates a degree-one through degree-nine Bézier segment from its controls.</summary>
    /// <param name="controls">The immutable ordered control points.</param>
    /// <exception cref="ArgumentException">The control count is outside the supported range.</exception>
    public ProfileBezier(ImmutableArray<Point2d> controls)
    {
        if (controls.IsDefault || controls.Length is < 2 or > 10)
            throw new ArgumentException("A profile Bézier requires two through ten controls.", nameof(controls));
        Controls = controls;
    }

    /// <summary>The segment's immutable control points in traversal order.</summary>
    public ImmutableArray<Point2d> Controls { get; }

    /// <inheritdoc/>
    public override Point2d Start => Controls[0];

    /// <inheritdoc/>
    public override Point2d End => Controls[^1];

    /// <inheritdoc/>
    public override PlanarProfileSegment Reverse() => new ProfileBezier([.. Controls.Reverse()]);

    internal override HomogeneousPoint2d[][] BuildSpans()
    {
        var controls = new HomogeneousPoint2d[Controls.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = Lift(Controls[i]);
        return [controls];
    }
}
