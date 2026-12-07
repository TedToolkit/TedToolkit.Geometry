// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface/p8.rs::{same_analytic_surface,revolved_within}.

namespace TedToolkit.Geometry;

/// <summary>Compares analytic surface supports over a model-space region.</summary>
public static partial class AnalyticSurfaceComparison
{
    private const int MaximumBoxes = 256;

    /// <summary>Compares two analytic definitions using a finite region of model space.</summary>
    /// <param name="first">The first analytic face label.</param>
    /// <param name="second">The second analytic face label.</param>
    /// <param name="region">The closed finite box enclosing the portion to compare.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance.</param>
    /// <param name="coincident">Whether the definitions match directly or a bounded comparison establishes proximity.</param>
    /// <param name="cancellationToken">Cancels subdivision of the region.</param>
    /// <returns>True when the two definitions have a supported comparison.</returns>
    /// <remarks>A cylinder is a zero-slope cone. A torus with negligible major radius is compared as a sphere.
    /// Cones and spheres can also match locally when the region contains only portions within tolerance. This bounded
    /// comparison uses outward enclosures and declines a match when it exhausts its subdivision budget.</remarks>
    /// <exception cref="ArgumentNullException">A label is null.</exception>
    /// <exception cref="ArgumentException">A supported label has an invalid frame or dimension.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The region or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryAreCoincident(IBrepFaceLabel first, IBrepFaceLabel second, Bounds3d region, double tolerance,
        out bool coincident, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!region.IsValid || !region.IsBounded || !region.IsDefined || !region.Size.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(region), "A finite ordered comparison box is required.");
        cancellationToken.ThrowIfCancellationRequested();

        var firstCone = ReadCone(first, nameof(first));
        var secondCone = ReadCone(second, nameof(second));
        if (firstCone is { } coneA && secondCone is { } coneB)
        {
            coincident = ConesMatch(coneA, coneB, region, tolerance) ||
                WithinRegion(coneA.GetRevolved(), coneB.GetRevolved(), region, tolerance, cancellationToken);
            return true;
        }

        var ballA = ReadSphere(first, tolerance, nameof(first));
        var ballB = ReadSphere(second, tolerance, nameof(second));
        if (first is TorusFaceLabel torusA && second is TorusFaceLabel torusB)
        {
            if (ballA.HasValue || ballB.HasValue)
                coincident = ballA is { } a && ballB is { } b && SpheresMatch(a, b, tolerance);
            else
                coincident = torusA.Frame.IsCoaxialWith(torusB.Frame, tolerance, region.Size.Length) &&
                    torusA.Frame.Origin.OffsetFrom(torusB.Frame.Origin).Length <= tolerance &&
                    Math.Abs(torusA.MajorRadius - torusB.MajorRadius) <= tolerance &&
                    Math.Abs(torusA.MinorRadius - torusB.MinorRadius) <= tolerance;
            return true;
        }

        if (ballA is { } firstBall && ballB is { } secondBall)
        {
            coincident = SpheresMatch(firstBall, secondBall, tolerance) ||
                WithinRegion(new(firstBall.Center, null, firstBall.Radius, 0), new(secondBall.Center, null, secondBall.Radius, 0),
                    region, tolerance, cancellationToken);
            return true;
        }

        coincident = false;
        return false;
    }

    private static bool ConesMatch(ConeDefinition first, ConeDefinition second, Bounds3d region, double tolerance)
    {
        if (!first.Frame.IsCoaxialWith(second.Frame, tolerance, region.Size.Length))
            return false;

        var axis = first.Frame.ZAxis;
        var otherAxis = second.Frame.ZAxis;
        var height = first.Frame.Origin.OffsetFrom(second.Frame.Origin).Dot(otherAxis);
        var radius = second.Radius + second.Slope * height;
        var slope = otherAxis.Dot(axis) < 0 ? -second.Slope : second.Slope;
        var sameSign = true;
        var oppositeSign = true;
        foreach (var point in region.GetCorners())
        {
            var h = point.OffsetFrom(first.Frame.Origin).Dot(axis);
            var a = first.Radius + first.Slope * h;
            var b = radius + slope * h;
            sameSign &= Math.Abs(a - b) <= tolerance;
            oppositeSign &= Math.Abs(a + b) <= tolerance;
        }
        return sameSign || oppositeSign;
    }

    private static bool SpheresMatch((Point3d Center, double Radius) first, (Point3d Center, double Radius) second,
        double tolerance) => first.Center.OffsetFrom(second.Center).Length <= tolerance &&
        Math.Abs(first.Radius - second.Radius) <= tolerance;

    private static bool WithinRegion(Revolved first, Revolved second, Bounds3d region, double tolerance, CancellationToken cancellationToken)
    {
        var pending = new Stack<Bounds3d>();
        pending.Push(region);
        var examined = 0;
        while (pending.TryPop(out var part))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++examined > MaximumBoxes)
                return false;
            var corners = part.GetCorners();
            var center = new RoundedVector3d(part.Midpoint);
            var a = MeasureCell(first, center, corners);
            var b = MeasureCell(second, center, corners);
            if (a.Misses(tolerance) && b.Misses(tolerance) ||
                SeparationBound(first, second, a, b, center, corners) <= tolerance)
                continue;
            if (!TrySplit(first, second, part, tolerance, out var lower, out var upper))
                return false;
            pending.Push(lower);
            pending.Push(upper);
        }
        return true;
    }

    private static RevolvedCell MeasureCell(Revolved surface, RoundedVector3d center, IReadOnlyList<Point3d> corners)
    {
        var radial = surface.Across(center - surface.Origin);
        var radius = surface.RadiusAt(new(corners[0]));
        var reach = 0d;
        foreach (var corner in corners)
        {
            var point = new RoundedVector3d(corner);
            reach = Math.Max(reach, surface.Across(point - center).Length().High);
            radius = radius.Hull(surface.RadiusAt(point));
        }
        return new(radial, radial.Length(), reach, radius);
    }

    private static double SeparationBound(Revolved first, Revolved second, RevolvedCell a, RevolvedCell b, RoundedVector3d center,
        IReadOnlyList<Point3d> corners)
    {
        if (!(a.MinimumRadialDistance > 0 && b.MinimumRadialDistance > 0) || a.RadiusSign == 0 || b.RadiusSign == 0)
            return double.PositiveInfinity;

        var sine = first.Axis is { } x && second.Axis is { } y ? x.Cross(y).Length().High : 0;
        var reach = 0d;
        foreach (var corner in corners)
            reach = Math.Max(reach, (new RoundedVector3d(corner) - center).Length().High);
        var tilt = (RoundedInterval)sine * reach;
        var radialDifference = (b.Radial - a.Radial).Length();
        var gradient = 2 * (radialDifference + tilt) / Math.Max(a.MinimumRadialDistance, b.MinimumRadialDistance);
        var heightDifference = b.RadialDistance - a.RadialDistance;
        var cornerGap = 0d;
        foreach (var corner in corners)
        {
            var point = new RoundedVector3d(corner);
            var firstRadius = a.RadiusSign * first.RadiusAt(point);
            var secondRadius = b.RadiusSign * second.RadiusAt(point);
            cornerGap = Math.Max(cornerGap, (heightDifference + firstRadius - secondRadius).Magnitude);
        }
        return (cornerGap + gradient * Math.Min(a.Reach, b.Reach) + tilt).High;
    }

    private static bool TrySplit(Revolved first, Revolved second, Bounds3d region, double tolerance, out Bounds3d lower, out Bounds3d upper)
    {
        ReadOnlySpan<Vector3d> axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        var splitAxis = 0;
        var longestAcross = 0d;
        for (var i = 0; i < axes.Length; i++)
        {
            var direction = new RoundedVector3d(axes[i]);
            var width = region.GetAxis(i).Length * Math.Max(first.Across(direction).Length().High, second.Across(direction).Length().High);
            if (width > longestAcross)
                (splitAxis, longestAcross) = (i, width);
        }
        var range = region.GetAxis(splitAxis);
        var middle = range.Midpoint;
        lower = upper = default;
        return longestAcross > tolerance && range.Min < middle && middle < range.Max &&
            region.TryWithMaximum(splitAxis, middle, out lower) && region.TryWithMinimum(splitAxis, middle, out upper);
    }

    private static ConeDefinition? ReadCone(IBrepFaceLabel label, string name)
    {
        var cone = label switch
        {
            CylinderFaceLabel cylinder => new ConeDefinition(cylinder.Frame, cylinder.Radius, 0),
            ConeFaceLabel conical when Math.Abs(conical.HalfAngleRadians) < Math.PI / 2 =>
                new ConeDefinition(conical.Frame, conical.RadiusAtOrigin, Math.Tan(conical.HalfAngleRadians)),
            ConeFaceLabel => throw new ArgumentException("The cone half angle must be within (-π/2, π/2).", name),
            _ => (ConeDefinition?)null,
        };
        if (cone is { } definition)
            ValidateDefinition(definition.Frame, definition.Radius, name);
        return cone;
    }

    private static (Point3d Center, double Radius)? ReadSphere(IBrepFaceLabel label, double tolerance, string name)
    {
        if (label is SphereFaceLabel ball)
        {
            ValidateDefinition(ball.Frame, ball.Radius, name);
            return (ball.Frame.Origin, ball.Radius);
        }
        if (label is TorusFaceLabel torus)
        {
            ValidateDefinition(torus.Frame, torus.MajorRadius, name);
            ValidateDefinition(torus.Frame, torus.MinorRadius, name);
            if (torus.MajorRadius <= tolerance)
                return (torus.Frame.Origin, torus.MinorRadius);
        }
        return null;
    }

    private static void ValidateDefinition(Frame3d frame, double radius, string name)
    {
        if (!frame.IsValid() || !frame.Origin.IsFinite || !(radius >= 0 && double.IsFinite(radius)))
            throw new ArgumentException("The analytic definition requires a finite valid frame and radius.", name);
    }

    private readonly record struct ConeDefinition(Frame3d Frame, double Radius, double Slope)
    {
        public Revolved GetRevolved()
        {
            var direction = new RoundedVector3d(Frame.ZAxis);
            return new(Frame.Origin, direction / direction.Length(), Radius, Slope);
        }
    }

    private readonly record struct Revolved
    {
        public Revolved(Point3d origin, RoundedVector3d? axis, double radius, double slope)
        {
            Origin = new(origin);
            Axis = axis;
            Radius = radius;
            Slope = slope;
        }

        public RoundedVector3d Origin { get; }
        public RoundedVector3d? Axis { get; }
        private double Radius { get; }
        private double Slope { get; }
        public RoundedVector3d Across(RoundedVector3d vector) => Axis is { } a ? vector - a * vector.Dot(a) : vector;
        public RoundedInterval RadiusAt(RoundedVector3d point) => Axis is { } a ? Radius + Slope * (point - Origin).Dot(a) : Radius;
    }

    private readonly record struct RevolvedCell(RoundedVector3d Radial, RoundedInterval RadialDistance, double Reach,
        RoundedInterval Radius)
    {
        public int RadiusSign => Radius.Low > 0 ? 1 : Radius.High < 0 ? -1 : 0;
        public double MinimumRadialDistance => (RadialDistance - Reach).Low;

        public bool Misses(double tolerance)
        {
            if (!Radius.IsFinite || !RadialDistance.IsFinite || !double.IsFinite(Reach))
                return false;
            var minimumRadius = RadiusSign switch { > 0 => Radius.Low, < 0 => -Radius.High, _ => 0 };
            return MinimumRadialDistance > ((RoundedInterval)Radius.Magnitude + tolerance).High ||
                (RadialDistance + Reach).High < ((RoundedInterval)minimumRadius - tolerance).Low;
        }
    }
}
