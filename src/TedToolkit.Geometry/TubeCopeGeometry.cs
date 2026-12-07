// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/tube_cope.rs in SolidCore.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The straight stock at one end of a swept tube.</summary>
/// <param name="Origin">The path endpoint.</param>
/// <param name="Axis">The unit direction into the stock.</param>
/// <param name="SectionX">The first unit section axis.</param>
/// <param name="SectionY">The second unit section axis, equal to the stock axis crossed with the first.</param>
/// <param name="Length">The straight stock length in model units.</param>
public readonly record struct TubeCopeTerminal(Point3d Origin, Vector3d Axis, Vector3d SectionX, Vector3d SectionY, double Length);

/// <summary>The outside cylinder of a tube that meets the terminal.</summary>
/// <param name="Origin">The start of the mate's axis.</param>
/// <param name="Axis">The unit direction from the start.</param>
/// <param name="Radius">The outside radius.</param>
/// <param name="Length">The mate length.</param>
/// <param name="CopedStart">The cut depth from the mate's start.</param>
/// <param name="CopedEnd">The cut depth from the mate's end.</param>
public readonly record struct TubeCopeMate(Point3d Origin, Vector3d Axis, double Radius, double Length, double CopedStart = 0, double CopedEnd = 0);

/// <summary>A mate support through the terminal origin, used to evaluate a retained cut.</summary>
/// <param name="Axis">The mate's unit axis.</param>
/// <param name="Radius">The mate's outside radius.</param>
public readonly record struct TubeCopeSupport(Vector3d Axis, double Radius);

/// <summary>A retained tube cut against one or more mating cylinders.</summary>
/// <param name="End">The original tube terminal.</param>
/// <param name="Radius">The tube's outside radius.</param>
/// <param name="Mates">The mate supports whose axes pass through the terminal origin.</param>
/// <param name="Depth">The retained depth of the cut into the stock.</param>
public sealed record TubeCopeDefinition(TubeCopeTerminal End, double Radius, ImmutableArray<TubeCopeSupport> Mates, double Depth);

/// <summary>The snapped mating cylinder and the maximum depth of the cut into the stock.</summary>
/// <param name="SnappedOrigin">The mate origin moved so the axis passes through the terminal.</param>
/// <param name="Depth">The maximum cut depth.</param>
public readonly record struct TubeCopeFit(Point3d SnappedOrigin, double Depth);

/// <summary>The applicable geometric reason a mate cannot cut a terminal.</summary>
public enum TubeCopeRefusalKind
{
    /// <summary>The mate fits.</summary>
    None,
    /// <summary>The mate axis misses the terminal origin by more than the allowed snap.</summary>
    OffAxis,
    /// <summary>The mate's diameter is smaller than the stock diameter.</summary>
    Smaller,
    /// <summary>The joint sine is below the allowed minimum.</summary>
    Parallel,
    /// <summary>The cut reaches the end of the straight stock.</summary>
    PastTerminal,
    /// <summary>The cut reaches a cap of the mate.</summary>
    MateEnd,
    /// <summary>The cut reaches an existing cut of the mate.</summary>
    MateCope,
    /// <summary>The mate may also intersect another swept portion of the stock.</summary>
    MeetsOther,
}

/// <summary>A fit refusal and any measurements that caused it.</summary>
/// <param name="Kind">The refusal category.</param>
/// <param name="AxisDistance">The miss distance when the axes are off center.</param>
/// <param name="Diameters">The two outside diameters when the mate is too small.</param>
/// <param name="Sine">The joint sine when the axes are nearly parallel.</param>
public readonly record struct TubeCopeRefusal(TubeCopeRefusalKind Kind, double? AxisDistance = null,
    (double Mate, double Stock)? Diameters = null, double? Sine = null);

/// <summary>A geometric refusal from the tube cut development.</summary>
public enum TubeCopeTemplateRefusal
{
    /// <summary>The development succeeded.</summary>
    None,
    /// <summary>The required segment count exceeds the supplied limit.</summary>
    TooManySegments,
    /// <summary>A developed station exceeds the retained cut depth.</summary>
    OutsideDepth,
}

/// <summary>The geometric development of a tube's outside cut.</summary>
/// <param name="Points">Pairs of circumferential distance from the seam and axial station into the stock.</param>
/// <param name="SeamDirection">The radial unit direction at the seam.</param>
/// <param name="Circumference">The outside circumference.</param>
/// <param name="OuterDiameter">The outside diameter.</param>
public sealed record TubeCopeTemplate(ImmutableArray<Point2d> Points, Vector3d SeamDirection, double Circumference, double OuterDiameter);

/// <summary>Checks cylinder-to-cylinder end fits and produces geometric developments of retained cuts.</summary>
public static class TubeCopeGeometry
{
    /// <summary>The largest axis miss that can be snapped to the terminal origin.</summary>
    public const double AxisSnap = 1e-7;
    /// <summary>The smallest joint sine accepted for a cut.</summary>
    public const double MinimumSine = 1e-3;
    private const double Clearance = 1e-5;

    /// <summary>Creates a stock terminal from the section plane and the length of straight stock.</summary>
    /// <param name="origin">The original endpoint on the swept path.</param>
    /// <param name="sectionX">The first unit section axis.</param>
    /// <param name="sectionY">The second unit section axis.</param>
    /// <param name="length">The straight stock length in (1e-6, 2e9].</param>
    /// <param name="atEnd">Whether the section belongs to the end of the path. At that end the stock axis and section Y turn around.</param>
    /// <returns>The terminal oriented into the stock.</returns>
    /// <exception cref="ArgumentException">The section is outside the supported coordinate range, its axes are invalid, or the length is invalid.</exception>
    public static TubeCopeTerminal CreateTerminal(Point3d origin, Vector3d sectionX, Vector3d sectionY, double length, bool atEnd)
    {
        var normal = sectionX.Cross(sectionY);
        var end = atEnd ? new TubeCopeTerminal(origin, normal.Scale(-1), sectionX, sectionY.Scale(-1), length) :
            new TubeCopeTerminal(origin, normal, sectionX, sectionY, length);
        return IsValidTerminal(end) ? end : throw new ArgumentException("A finite orthonormal section and a usable straight length are required.");
    }

    /// <summary>Checks the terminal's coordinates, right-handed unit axes and straight length.</summary>
    public static bool IsValidTerminal(TubeCopeTerminal end) => IsModelPoint(end.Origin) && IsUnit(end.Axis) && IsUnit(end.SectionX) &&
        IsUnit(end.SectionY) && end.SectionX.Cross(end.SectionY).Subtract(end.Axis).Length <= 1e-8 &&
        Math.Abs(end.SectionX.Dot(end.SectionY)) <= 1e-8 && end.Length > 1e-6 && end.Length <= 2e9;

    /// <summary>Checks the mate's coordinates, unit axis, radius, length and retained depths.</summary>
    public static bool IsValidMate(TubeCopeMate mate) => IsModelPoint(mate.Origin) && IsUnit(mate.Axis) && IsTubeRadius(mate.Radius) &&
        mate.Length is >= 1e-6 and <= 2e9 && mate.CopedStart >= 0 && mate.CopedStart <= mate.Length &&
        mate.CopedEnd >= 0 && mate.CopedEnd <= mate.Length;

    /// <summary>Encloses a straight swept piece and its radial padding.</summary>
    public static Bounds3d GetLineBounds(LineSegment3d line, double padding) => new Bounds3d(line.Start, line.End).Expand(padding);

    /// <summary>Encloses a circular bend by its full bend radius and the radial padding.</summary>
    public static Bounds3d GetArcBounds(Point3d through, Point3d center, double padding) =>
        new Bounds3d(center).Expand(through.OffsetFrom(center).Length + padding);

    /// <summary>Checks whether a mate can cut a tube's straight end.</summary>
    /// <param name="end">The tube terminal.</param>
    /// <param name="radius">The tube outside radius in [0.005, 5000].</param>
    /// <param name="mate">The mate's outside cylinder and existing end cuts.</param>
    /// <param name="otherPieces">Bounds of the other swept portions of the stock.</param>
    /// <param name="fit">The snapped support and cut depth on success.</param>
    /// <param name="refusal">The geometric reason for a refusal, or the default value on success.</param>
    /// <returns>True when the mate fits and has clearance from stock and mate ends.</returns>
    /// <exception cref="ArgumentException">An end, mate or radius is invalid.</exception>
    public static bool TryFit(TubeCopeTerminal end, double radius, TubeCopeMate mate, ReadOnlySpan<Bounds3d> otherPieces,
        out TubeCopeFit fit, out TubeCopeRefusal refusal)
    {
        if (!IsValidTerminal(end) || !IsValidMate(mate) || !IsTubeRadius(radius))
            throw new ArgumentException("The terminal, mate and stock radius must be valid.");
        fit = default;
        var axis = Normalize(mate.Axis);
        var q = end.Origin.OffsetFrom(mate.Origin);
        var along = q.Dot(axis);
        var distance = q.Subtract(axis.Scale(along)).Length;
        var cosine = Normalize(end.Axis).Dot(axis);
        var sine = Math.Sqrt(Math.Max(0, 1 - cosine * cosine));
        var origin = end.Origin.Along(axis, -along);
        var depth = (mate.Radius + Math.Abs(cosine) * radius) / sine;
        var lo = along + Math.Min(0, cosine * depth) - radius * sine;
        var hi = along + Math.Max(0, cosine * depth) + radius * sine;
        if (distance > AxisSnap)
            refusal = new(TubeCopeRefusalKind.OffAxis, AxisDistance: distance);
        else if (mate.Radius < radius)
            refusal = new(TubeCopeRefusalKind.Smaller, Diameters: (2 * mate.Radius, 2 * radius));
        else if (sine < MinimumSine)
            refusal = new(TubeCopeRefusalKind.Parallel, Sine: sine);
        else if (depth >= end.Length - Clearance)
            refusal = new(TubeCopeRefusalKind.PastTerminal);
        else if (lo <= Clearance || hi >= mate.Length - Clearance)
            refusal = new(TubeCopeRefusalKind.MateEnd);
        else if (lo <= mate.CopedStart + Clearance || hi >= mate.Length - mate.CopedEnd - Clearance)
            refusal = new(TubeCopeRefusalKind.MateCope);
        else
        {
            var tool = GetLineBounds(new(origin, origin.Along(axis, mate.Length)), mate.Radius);
            foreach (var box in otherPieces)
                if (box.TryIntersect(tool, out _))
                {
                    refusal = new(TubeCopeRefusalKind.MeetsOther);
                    return false;
                }
            fit = new(origin, depth);
            refusal = default;
            return true;
        }
        return false;
    }

    /// <summary>Develops a retained tube cut onto circumferential and axial coordinates.</summary>
    /// <param name="cope">The retained cut and all mate supports through the endpoint.</param>
    /// <param name="seamRadians">The seam angle measured from section X toward section Y.</param>
    /// <param name="tolerance">The positive interpolation error allowance in model units.</param>
    /// <param name="maximumSegments">The maximum number of intervals in the development.</param>
    /// <param name="template">The points and dimensions on success. Both copies of the seam are included.</param>
    /// <param name="refusal">The reason the development could not be built, or the default value on success.</param>
    /// <param name="cancellationToken">Cancels the development during sampling.</param>
    /// <returns>Whether the bounded development could be produced.</returns>
    /// <exception cref="ArgumentException">The retained cut, seam or tolerance is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The segment limit is negative.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryBuildTemplate(TubeCopeDefinition cope, double seamRadians, double tolerance, int maximumSegments,
        [NotNullWhen(true)] out TubeCopeTemplate? template, out TubeCopeTemplateRefusal refusal, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(cope);
        ArgumentOutOfRangeException.ThrowIfNegative(maximumSegments);
        if (!IsValidTerminal(cope.End) || !IsTubeRadius(cope.Radius) || cope.Mates.IsDefaultOrEmpty ||
            !(Math.Abs(seamRadians) <= 1e6) || !(tolerance > 0 && double.IsFinite(tolerance)) || !(cope.Depth > 0 && double.IsFinite(cope.Depth)))
            throw new ArgumentException("A valid cope, seam and positive tolerance are required.");

        template = null;
        var axis = Normalize(cope.End.Axis);
        var x = Normalize(cope.End.SectionX);
        var y = Normalize(cope.End.SectionY);
        var radius = cope.Radius;
        var slope = 0d;
        var mates = new (Vector3d Axis, double Cosine, double Complement, double RadiusDelta)[cope.Mates.Length];
        for (var i = 0; i < mates.Length; i++)
        {
            var mate = cope.Mates[i];
            if (!IsUnit(mate.Axis) || !double.IsFinite(mate.Radius) || mate.Radius < radius)
                throw new ArgumentException("Each mate needs a unit axis and a radius at least as large as the stock.", nameof(cope));
            var unit = Normalize(mate.Axis);
            var cosine = Math.Clamp(axis.Dot(unit), -1, 1);
            var complement = 1 - cosine * cosine;
            var sine = Math.Sqrt(complement);
            if (sine < MinimumSine)
                throw new ArgumentException("Each mating axis must be sufficiently transverse to the stock.", nameof(cope));
            slope = Math.Max(slope, radius * (1 + Math.Abs(cosine)) / sine);
            mates[i] = (unit, cosine, complement, mate.Radius * mate.Radius - radius * radius);
        }

        var step = Math.Min(tolerance / slope, Math.Sqrt(4 * tolerance / radius));
        var required = Math.Max(16, Math.Ceiling(Math.Tau / step));
        if (!(required <= maximumSegments && required < Array.MaxLength))
        {
            refusal = TubeCopeTemplateRefusal.TooManySegments;
            return false;
        }

        var count = (int)required;
        var points = ImmutableArray.CreateBuilder<Point2d>(count + 1);
        var circumference = Math.Tau * radius;
        for (var i = 0; i <= count; i++)
        {
            if ((i & 127) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var theta = seamRadians + Math.Tau * (i == count ? 0 : i / (double)count);
            var radial = SectionDirection(theta).Scale(radius);
            var station = 0d;
            foreach (var (unit, cosine, complement, radiusDelta) in mates)
            {
                var w = radial.Dot(unit);
                var hit = (cosine * w + Math.Sqrt(w * w + complement * radiusDelta)) / complement;
                station = Math.Max(station, hit);
            }
            if (!(station <= cope.Depth + Clearance && double.IsFinite(station)))
            {
                refusal = TubeCopeTemplateRefusal.OutsideDepth;
                return false;
            }
            points.Add(new(circumference * i / count, station));
        }
        refusal = default;
        template = new(points.MoveToImmutable(), SectionDirection(seamRadians), circumference, 2 * radius);
        return true;

        Vector3d SectionDirection(double theta)
        {
            var (sin, cos) = Math.SinCos(theta);
            return x.Scale(cos).Add(y.Scale(sin));
        }
    }

    /// <summary>Checks whether two end cuts reach within the required clearance or contain nonfinite data.</summary>
    public static bool EndsCross(double startDepth, double endDepth, double length) =>
        !double.IsFinite(startDepth) || !double.IsFinite(endDepth) || !double.IsFinite(length) || startDepth + endDepth >= length - Clearance;

    private static bool IsUnit(Vector3d axis) => axis.IsFinite && Math.Abs(axis.Length - 1) <= 1e-8;
    private static bool IsTubeRadius(double radius) => radius is >= .005 and <= 5000;
    private static bool IsModelPoint(Point3d point) => point.IsFinite && point.OffsetFrom(default).Length <= 2e9;
    private static Vector3d Normalize(Vector3d axis) => axis.Divide(Math.Sqrt(axis.LengthSquared));
}
