// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body and Gap in solidcore/src/teeth/mesh.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The sampled clearance between two toothed boundaries.</summary>
/// <param name="Distance">The signed distance in model units. Negative values indicate penetration.</param>
/// <param name="At">The point on one boundary where the clearance was measured.</param>
public readonly record struct ToothGap(double Distance, Point2d At);

/// <summary>The geometric placement or work limit that prevented a tooth clearance measurement.</summary>
public enum ToothMeasurementRefusal
{
    /// <summary>A placed boundary has a nonfinite coordinate.</summary>
    NonfiniteBoundary,
    /// <summary>The driving part's axis is outside the supported coordinate range.</summary>
    FirstAxis,
    /// <summary>The following part's angle or axis cannot define its placement.</summary>
    SecondPlacement,
    /// <summary>The clearance measurement would exceed its chord comparison budget.</summary>
    TooManyComparisons,
    /// <summary>The angular sweep would exceed its sample budget.</summary>
    TooManySweepSamples,
}

/// <summary>A failed clearance measurement or angular sweep.</summary>
public sealed class ToothMeasurementException : InvalidOperationException
{
    internal ToothMeasurementException(ToothMeasurementRefusal reason) : base($"The tooth measurement failed ({reason}).") => Reason = reason;

    /// <summary>The placement or work limit that prevented the measurement.</summary>
    public ToothMeasurementRefusal Reason { get; }
}

/// <summary>A planar part represented by a closed, counterclockwise polygonal boundary and its material side.</summary>
public sealed partial class ToothBody
{
    /// <summary>The largest supported boundary point count.</summary>
    public const int MaximumBoundaryPoints = 8_000_000;

    private ToothBody(ImmutableArray<Point2d> boundary, ToothMaterialSide materialSide)
    {
        Boundary = boundary;
        MaterialSide = materialSide;
    }

    /// <summary>The closed boundary without its repeated final point.</summary>
    public ImmutableArray<Point2d> Boundary { get; }

    /// <summary>The side of the boundary occupied by the part's material.</summary>
    public ToothMaterialSide MaterialSide { get; }

    /// <summary>Checks and copies a closed, counterclockwise chain in the part's local coordinates.</summary>
    /// <param name="boundary">At least three points without a repeated final point.</param>
    /// <param name="materialSide">The side occupied by material.</param>
    /// <exception cref="ArgumentOutOfRangeException">The point count or material side is outside the supported range.</exception>
    /// <exception cref="ToothOutlineException">The boundary contains invalid coordinates, has the wrong orientation, or crosses itself.</exception>
    public static ToothBody Create(ReadOnlySpan<Point2d> boundary, ToothMaterialSide materialSide)
    {
        ValidateCount(boundary.Length);
        ValidateMaterialSide(materialSide);
        var size = 0d;
        foreach (var point in boundary)
        {
            if (!point.IsFinite || Math.Abs(point.X) > ToothOutline.MaximumLength || Math.Abs(point.Y) > ToothOutline.MaximumLength)
                throw new ToothOutlineException(ToothOutlineRefusal.NonfiniteGeometry);
            size = Math.Max(size, Math.Max(Math.Abs(point.X), Math.Abs(point.Y)));
        }
        ImmutableArray<Point2d> points = [.. boundary];
        var ring = new ToothOutlineRing(points, 1);
        if (!(ring.GetDoubledArea() > 0))
            throw new ToothOutlineException(ToothOutlineRefusal.NotCounterClockwise);
        if (ring.CrossesItself(1e-9 * (1 + size)))
            throw new ToothOutlineException(ToothOutlineRefusal.CrossesItself);
        return new(points, materialSide);
    }

    /// <summary>Uses the certified polygonal sampling of a checked tooth outline as a measuring boundary.</summary>
    public static ToothBody FromOutline(ToothOutline outline, ToothMaterialSide materialSide)
    {
        ArgumentNullException.ThrowIfNull(outline);
        ValidateMaterialSide(materialSide);
        var points = outline.GetPoints();
        ValidateCount(points.Length);
        return new(points, materialSide);
    }

    /// <summary>Rotates local coordinates about the origin and translates the origin to the supplied axis.</summary>
    /// <param name="angleRadians">The counterclockwise rotation.</param>
    /// <param name="axis">The position of the local origin after placement.</param>
    /// <remarks>Placement applies the coordinates as supplied. A clearance measurement rejects nonfinite results.</remarks>
    public ToothBody Place(double angleRadians, Point2d axis)
    {
        var (sine, cosine) = Math.SinCos(angleRadians);
        var points = ImmutableArray.CreateBuilder<Point2d>(Boundary.Length);
        foreach (var point in Boundary)
        {
            var rotated = ToothOutline.Rotate(point, sine, cosine);
            points.Add(new(rotated.X + axis.X, rotated.Y + axis.Y));
        }
        return new(points.MoveToImmutable(), MaterialSide);
    }

    internal Point2d GetPoint(int index) => Boundary[index % Boundary.Length];

    private static void ValidateCount(int count)
    {
        if (count is < 3 or > MaximumBoundaryPoints)
            throw new ArgumentOutOfRangeException(nameof(count));
    }

    private static void ValidateMaterialSide(ToothMaterialSide materialSide)
    {
        if (materialSide is not ToothMaterialSide.Inside and not ToothMaterialSide.Outside)
            throw new ArgumentOutOfRangeException(nameof(materialSide));
    }
}
