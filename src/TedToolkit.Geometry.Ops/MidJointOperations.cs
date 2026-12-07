// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/mid_joint.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Ops.MidSheetOperations;

namespace TedToolkit.Geometry.Ops;

/// <summary>Constructs portable straight, elliptical, and circular mid-sheet joints.</summary>
public static class MidJointOperations
{
    private const double BooleanTolerance = 1e-7;

    /// <summary>Returns the line two portable planes meet on.</summary>
    /// <inheritdoc cref="MidJointGeometry3d.IntersectPlanes" path="/returns|/exception"/>
    public static MidJointLineRecord? IntersectPlanes(OutwardPlaneRecord first, OutwardPlaneRecord second,
        MidJointTolerances? tolerances = null) =>
        MidJointGeometry3d.IntersectPlanes(ReadPlane(first), ReadPlane(second), tolerances) is { } line ? WriteLine(line) : null;

    /// <summary>Extends or trims a polygon to a parallel line along its two adjacent edges.</summary>
    /// <inheritdoc cref="MidJointGeometry3d.MoveEdgeOntoLine" path="/returns|/exception"/>
    public static ImmutableArray<Coordinate3>? MoveEdgeOntoLine(ReadOnlySpan<Coordinate3> polygon, int edge,
        MidJointLineRecord line, MidJointTolerances? tolerances = null)
    {
        if (polygon.Length > MidJointGeometry3d.MaximumCorners)
            throw new ArgumentException("The polygon exceeds the corner limit.", nameof(polygon));
        return MidJointGeometry3d.MoveEdgeOntoLine(ReadPoints(polygon), edge, ReadLine(line), tolerances) is { } moved
            ? Write(moved.AsSpan())
            : null;
    }

    /// <summary>Returns a portable analytic plane-cylinder section.</summary>
    /// <inheritdoc cref="MidJointGeometry3d.IntersectCylinder" path="/returns|/exception"/>
    public static MidJointCylinderSectionRecord? IntersectCylinder(OutwardPlaneRecord plane, MidJointLineRecord axis,
        double radius, MidJointTolerances? tolerances = null) =>
        MidJointGeometry3d.IntersectCylinder(ReadPlane(plane), ReadLine(axis), radius, tolerances) switch
        {
            MidJointCylinderSection.Lines lines => new MidJointCylinderSectionRecord.Lines([.. lines.Curves.Select(WriteLine)]),
            MidJointCylinderSection.Ellipse { Curve: var curve, IsSquare: var square, IsTilted: var tilted } =>
                new MidJointCylinderSectionRecord.Ellipse(new(Write(curve.Center), Write(curve.Major), Write(curve.Minor)), square, tilted),
            _ => null,
        };

    /// <summary>Returns four portable counterclockwise rational quarters of the ellipse.</summary>
    /// <inheritdoc cref="MidJointGeometry3d.ReadEllipse(Frame3d, MidJointEllipse)" path="/exception"/>
    public static ImmutableArray<ProfileConicRecord> ReadEllipse(FrameRecord frame, MidJointEllipseRecord ellipse)
    {
        var conics = MidJointGeometry3d.ReadEllipse(Read(frame.Origin), ReadVector(frame.XAxis), ReadVector(frame.YAxis),
            new(Read(ellipse.Center), ReadVector(ellipse.Major), ReadVector(ellipse.Minor)));
        return [.. conics.Select(conic => new ProfileConicRecord(WritePoint(conic.First), WritePoint(conic.Apex),
            WritePoint(conic.Last), conic.Weight))];
    }

    /// <inheritdoc cref="MidJointGeometry3d.DistanceAlongAxisToPlane"/>
    public static double? DistanceAlongAxisToPlane(OutwardPlaneRecord plane, Coordinate3 point, Coordinate3 axis,
        MidJointTolerances? tolerances = null) =>
        MidJointGeometry3d.DistanceAlongAxisToPlane(ReadPlane(plane), Read(point), ReadVector(axis), tolerances);

    /// <inheritdoc cref="MidJointGeometry3d.ProjectRadiallyToCylinder"/>
    public static Coordinate3 ProjectRadiallyToCylinder(MidJointLineRecord axis, double radius, Coordinate3 point) =>
        Write(MidJointGeometry3d.ProjectRadiallyToCylinder(ReadLine(axis), radius, Read(point)));

    /// <summary>Tests whether a one-use circular edge has its entire supporting circle within the plane tolerance.</summary>
    /// <remarks>A bounded arc is tested over the entire circle. Edges with two uses and curves with only a circular label are excluded.</remarks>
    /// <exception cref="ArgumentException">A candidate circle, its plane, or the tolerance is invalid.</exception>
    public static bool HasCircularRimOnPlane(BrepRecord sheet, OutwardPlaneRecord plane, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(sheet);
        if (sheet.Edges.IsDefaultOrEmpty)
            return false;
        int[]? occurrenceCounts = null;
        for (var i = 0; i < sheet.Edges.Length; i++)
        {
            var edge = sheet.Edges[i];
            if (edge.Curve is not CircleRecord circle)
                continue;
            var uses = edge.Uses is { } declared
                ? declared.IsDefault ? 0 : declared.Length
                : (occurrenceCounts ??= CountOccurrences(sheet))[i];
            if (uses != 1)
                continue;
            if (MidJointGeometry3d.IsCircleOnPlane(ReadPlane(plane), Read(circle.Center),
                    ReadVector(circle.XAxis), ReadVector(circle.YAxis), circle.Radius, tolerance))
                return true;
        }
        return false;
    }

    /// <summary>Ends a flat sheet on circular joints wherever it covers the whole band beside the adjoining wall.</summary>
    /// <param name="shared">The shared sheet material.</param>
    /// <param name="filled">Regions where the sheet initially covers openings.</param>
    /// <param name="filledOver">The starting area over openings, returned unchanged if no filled region needs updating.</param>
    /// <param name="circles">The ordered circle joints.</param>
    /// <param name="tolerance">The length used in band coverage and remaining-area decisions.</param>
    /// <param name="cancellationToken">Cancels planar Boolean operations.</param>
    /// <returns>The sheet material, remaining area over openings, and the joined and partial circle indices.</returns>
    public static MidJointCircleResultRecord JoinOnCircles(ReadOnlySpan<PlanarProfileRegionRecord> shared,
        ReadOnlySpan<PlanarProfileRegionRecord> filled, double filledOver, ReadOnlySpan<MidJointCircleRecord> circles,
        double tolerance, CancellationToken cancellationToken = default)
    {
        if (shared.IsEmpty || circles.IsEmpty)
            return new([.. shared], filledOver, [], []);
        var current = ReadRegions(shared);
        ImmutableArray<PlanarProfileRegion>? remaining = null;
        var joined = ImmutableArray.CreateBuilder<int>();
        var partial = ImmutableArray.CreateBuilder<int>();
        for (var i = 0; i < circles.Length && !current.IsEmpty; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var circle = circles[i];
            var bands = MidJointGeometry3d.CreateCircleBands(new(new(circle.Center.X, circle.Center.Y), circle.Radius,
                circle.InnerRadius, circle.OuterRadius));
            var outside = Coverage(current, bands.Outside, tolerance, cancellationToken);
            var inside = outside == MidJointBandCoverage.Clear
                ? Coverage(current, bands.Inside, tolerance, cancellationToken)
                : MidJointBandCoverage.Clear;
            if (outside == MidJointBandCoverage.Partial || inside == MidJointBandCoverage.Partial)
            {
                partial.Add(i);
                continue;
            }

            PlanarProfileRegion cut;
            if (outside == MidJointBandCoverage.Whole)
            {
                var closed = Apply(current, bands.OuterDisk, PlanarBooleanOperation.Union, cancellationToken);
                current = Apply(closed, bands.JointDisk, PlanarBooleanOperation.Difference, cancellationToken);
                cut = bands.OuterDisk;
            }
            else if (inside == MidJointBandCoverage.Whole)
            {
                var floor = Apply(current, bands.Foot, PlanarBooleanOperation.Difference, cancellationToken);
                current = Apply(floor, bands.Rim, PlanarBooleanOperation.Union, cancellationToken);
                cut = bands.Foot;
            }
            else
                continue;

            if (!filled.IsEmpty)
            {
                remaining ??= ReadRegions(filled);
                if (!remaining.Value.IsEmpty)
                    remaining = Apply(remaining.Value, cut, PlanarBooleanOperation.Difference, cancellationToken);
            }
            joined.Add(i);
        }

        return new(joined.Count == 0 ? [.. shared] : [.. current.Select(PlanarProfileConverter.ToRecord)],
            remaining is { } left ? MidJointGeometry3d.GetRemainingArea(left.AsSpan(), tolerance) : filledOver,
            joined.ToImmutable(), partial.ToImmutable());
    }

    private static MidJointBandCoverage Coverage(ImmutableArray<PlanarProfileRegion> source, PlanarProfileRegion band,
        double tolerance, CancellationToken cancellationToken) => MidJointGeometry3d.ClassifyBandCoverage(
            Apply(source, band, PlanarBooleanOperation.Intersection, cancellationToken).AsSpan(), band, tolerance);

    private static ImmutableArray<PlanarProfileRegion> Apply(ImmutableArray<PlanarProfileRegion> source,
        PlanarProfileRegion region, PlanarBooleanOperation operation, CancellationToken cancellationToken) =>
        PlanarProfileBoolean.Combine(source.AsSpan(), [region], operation, BooleanTolerance, cancellationToken);

    private static ImmutableArray<PlanarProfileRegion> ReadRegions(ReadOnlySpan<PlanarProfileRegionRecord> regions)
    {
        var result = ImmutableArray.CreateBuilder<PlanarProfileRegion>(regions.Length);
        foreach (var region in regions)
            result.Add(PlanarProfileConverter.ToKernel(region));
        return result.MoveToImmutable();
    }

    private static int[] CountOccurrences(BrepRecord sheet)
    {
        var counts = new int[sheet.Edges.Length];
        if (sheet.Loops.IsDefaultOrEmpty)
            return counts;
        foreach (var loop in sheet.Loops)
        {
            if (loop.Trims.IsDefaultOrEmpty)
                continue;
            foreach (var trim in loop.Trims)
            {
                if (trim.Edge is not { } edge)
                    continue;
                if ((uint)edge >= (uint)counts.Length)
                    throw new ArgumentException("A trim refers to an edge outside the sheet.", nameof(sheet));
                counts[edge]++;
            }
        }
        return counts;
    }

    private static Line3d ReadLine(MidJointLineRecord line) => new(Read(line.Point), ReadVector(line.Direction));
    private static MidJointLineRecord WriteLine(Line3d line) => new(Write(line.Origin), Write(line.Direction));
    private static Coordinate2 WritePoint(Point2d point) => new(point.X, point.Y);
}
