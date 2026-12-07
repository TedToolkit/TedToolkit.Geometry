// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular bands and area allowances in SolidCore's surface/mid_joint.rs.

namespace TedToolkit.Geometry;

/// <summary>A circular mid-sheet joint in the flat sheet's coordinates.</summary>
public readonly record struct MidJointCircle(Point2d Center, double Radius, double InnerRadius, double OuterRadius);

/// <summary>The exact disks and oriented bands used to join a flat sheet to a cylindrical wall.</summary>
public sealed record MidJointBands(PlanarProfileRegion OuterDisk, PlanarProfileRegion JointDisk, PlanarProfileRegion InnerDisk,
    PlanarProfileRegion Rim, PlanarProfileRegion Foot, PlanarProfileRegion Outside, PlanarProfileRegion Inside);

/// <summary>The extent to which sheet material covers a band.</summary>
public enum MidJointBandCoverage
{
    /// <summary>The overlap is negligible at the supplied length tolerance.</summary>
    Clear,
    /// <summary>Some of the band is covered.</summary>
    Partial,
    /// <summary>The uncovered area is within the perimeter-based tolerance allowance.</summary>
    Whole,
}

public static partial class MidJointGeometry3d
{
    /// <summary>Builds the disks and thickness-wide bands around the radii of a contribution to a circle joint.</summary>
    /// <exception cref="ArgumentException">The circle is nonfinite, its radii are unordered, or the outer band overflows.</exception>
    public static MidJointBands CreateCircleBands(MidJointCircle circle)
    {
        var (_, radius, inner, outer) = circle;
        if (!(circle.Center.IsFinite && inner > 0 && radius >= inner && outer >= radius &&
              outer > inner && double.IsFinite(outer)))
            throw new ArgumentException("Joint radii must be finite and ordered from the inner radius to the outer radius.", nameof(circle));
        var width = outer - inner;
        var beyond = outer + width;
        if (!double.IsFinite(beyond))
            throw new ArgumentException("The outer band cannot be represented at finite coordinates.", nameof(circle));

        PlanarProfileLoop Outer(double r) => new([new ProfileArc(circle.Center, r, 0, Math.Tau)]);
        PlanarProfileRegion Disk(double r) => new(Outer(r), []);
        PlanarProfileRegion Ring(double from, double to) =>
            new(Outer(to), [new([new ProfileArc(circle.Center, from, Math.Tau, -Math.Tau)])]);
        return new(Disk(outer), Disk(radius), Disk(inner), Ring(inner, radius),
            Ring(inner, outer), Ring(outer, beyond), inner > width ? Ring(inner - width, inner) : Disk(inner));
    }

    /// <summary>Measures total material area, taking the absolute area of each boundary before subtracting holes.</summary>
    /// <returns>The area and its rounding bound, in square model units.</returns>
    /// <exception cref="ArgumentException">A region is invalid or its area exceeds the finite range.</exception>
    public static BoundedScalar GetRegionsArea(ReadOnlySpan<PlanarProfileRegion> regions)
    {
        var area = 0d;
        var bound = 0d;
        var size = 0d;
        var count = 0;
        foreach (var region in regions)
        {
            ArgumentNullException.ThrowIfNull(region);
            Accumulate(region.Outer, 1);
            if (!region.Holes.IsDefaultOrEmpty)
                foreach (var hole in region.Holes)
                    Accumulate(hole, -1);
        }
        bound += CertifiedGeometry.Gamma(count + 1) * size;
        if (!double.IsFinite(area) || !double.IsFinite(bound))
            throw new ArgumentException("The combined region area is not finite.", nameof(regions));
        return new(area, bound);

        void Accumulate(PlanarProfileLoop loop, int sign)
        {
            ArgumentNullException.ThrowIfNull(loop);
            var part = loop.GetSignedArea();
            var magnitude = Math.Abs(part.Value);
            area += sign * magnitude;
            bound += part.ErrorBound;
            size += magnitude;
            count++;
        }
    }

    /// <summary>Classifies the intersection of a sheet and a band using its area and perimeter.</summary>
    /// <param name="touched">The geometric intersection of the sheet with the band.</param>
    /// <param name="band">The whole material band.</param>
    /// <param name="tolerance">The finite nonnegative length tolerance.</param>
    /// <exception cref="ArgumentException">The tolerance or geometry is invalid or the allowance is not finite.</exception>
    public static MidJointBandCoverage ClassifyBandCoverage(ReadOnlySpan<PlanarProfileRegion> touched,
        PlanarProfileRegion band, double tolerance)
    {
        CheckAreaTolerance(tolerance);
        var overlap = GetRegionsArea(touched);
        if (overlap.Value <= tolerance * tolerance)
            return MidJointBandCoverage.Clear;
        var whole = GetRegionsArea([band]);
        var perimeter = LengthUpperBound(band.Outer);
        if (!band.Holes.IsDefaultOrEmpty)
            foreach (var hole in band.Holes)
                perimeter += LengthUpperBound(hole);
        var allowance = tolerance * perimeter + whole.ErrorBound + overlap.ErrorBound;
        if (!double.IsFinite(allowance))
            throw new ArgumentException("The band's perimeter allowance cannot be represented.", nameof(band));
        return whole.Value - overlap.Value <= allowance ? MidJointBandCoverage.Whole : MidJointBandCoverage.Partial;
    }

    /// <summary>Measures the remaining material, treating areas within the squared length tolerance as zero.</summary>
    public static double GetRemainingArea(ReadOnlySpan<PlanarProfileRegion> regions, double tolerance)
    {
        CheckAreaTolerance(tolerance);
        var area = GetRegionsArea(regions).Value;
        return area > tolerance * tolerance ? area : 0;
    }

    private static void CheckAreaTolerance(double tolerance)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static double LengthUpperBound(PlanarProfileLoop loop)
    {
        var length = 0d;
        foreach (var segment in loop.Segments)
            length += segment switch
            {
                ProfileLine line => line.Start.DistanceTo(line.End),
                ProfileArc arc => Math.Abs(arc.Radius * arc.SweepRadians),
                ProfileConic conic => conic.Start.DistanceTo(conic.Apex) + conic.Apex.DistanceTo(conic.End),
                ProfileBezier bezier => ControlPolygonLength(bezier),
                _ => throw new ArgumentException("The band's boundary segment is unsupported.", nameof(loop)),
            };
        return length;

        static double ControlPolygonLength(ProfileBezier bezier)
        {
            var length = 0d;
            for (var i = 1; i < bezier.Controls.Length; i++)
                length += bezier.Controls[i - 1].DistanceTo(bezier.Controls[i]);
            return length;
        }
    }
}
