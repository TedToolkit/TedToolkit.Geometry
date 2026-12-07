// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts strip_extent and stretches in SolidCore's plate_contact.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The longitudinal extent and transverse width of a defect in a contact strip.</summary>
/// <param name="Along">The finite limits of the defect along the strip.</param>
/// <param name="Across">The finite, nonnegative transverse width of the defect.</param>
public readonly record struct PlateStripDefect(ParameterInterval Along, double Across);

public static partial class PlateContactQueries
{
    internal static Frame3d CreateContactFrame(Plane3d plane)
    {
        var offset = ReadPlaneOffset(plane, nameof(plane));
        var n = plane.Normal;
        var (ax, ay, az) = (Math.Abs(n.X), Math.Abs(n.Y), Math.Abs(n.Z));
        var reference = ax <= ay && ax <= az ? new Vector3d(1, 0, 0) : ay <= az ? new(0, 1, 0) : new(0, 0, 1);
        var projected = reference.Subtract(n.Scale(reference.Dot(n)));
        if (!projected.TryNormalizeDirection(out var x) ||
            !Frame3d.TryReadOrthonormalAxes(n.Scale(offset).AsPoint(), x, n.Cross(x), out var frame))
            throw new ArgumentOutOfRangeException(nameof(plane), "The receiving plane's frame cannot be represented.");
        return frame;
    }

    /// <summary>Selects the narrowest plate-face pair bounding a planar contact strip.</summary>
    /// <param name="candidates">The outward planar faces incident to the strip.</param>
    /// <param name="stripFrame">The frame of the receiving plane, with Z pointing out of it.</param>
    /// <param name="strip">The contact strip profile in that frame.</param>
    /// <param name="tolerance">The finite nonnegative tolerance for extent and thickness comparisons.</param>
    /// <returns>The thickness-defining pair, a tie, or no pair.</returns>
    /// <exception cref="ArgumentNullException">The strip is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A plane, frame or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">An outer strip segment cannot be bounded in the requested direction.</exception>
    /// <exception cref="ArithmeticException">The strip's extent cannot be represented.</exception>
    public static PlateThicknessResult GetPlateFaces(ReadOnlySpan<Plane3d> candidates, Frame3d stripFrame,
        PlanarProfileRegion strip, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(strip);
        if (!stripFrame.IsValid())
            throw new ArgumentOutOfRangeException(nameof(stripFrame));
        return GetPlateFaces(candidates, stripFrame.ZAxis, tolerance, direction => GetStripExtent(strip, stripFrame, direction));
    }

    /// <summary>Measures the range of spatial levels occupied by a planar strip along an in-plane direction.</summary>
    /// <param name="strip">The strip profile with a bounded outer boundary.</param>
    /// <param name="frame">The frame mapping the strip coordinates to model space.</param>
    /// <param name="direction">A unit direction parallel to the strip plane.</param>
    /// <returns>The minimum and maximum signed levels along the direction.</returns>
    /// <exception cref="ArgumentNullException">The strip is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The frame or direction is invalid.</exception>
    /// <exception cref="NotSupportedException">A segment on the outer boundary is unsupported.</exception>
    /// <exception cref="ArithmeticException">A projected point cannot be represented.</exception>
    public static ParameterInterval GetStripExtent(PlanarProfileRegion strip, Frame3d frame, Vector3d direction)
    {
        ArgumentNullException.ThrowIfNull(strip);
        if (!frame.IsValid())
            throw new ArgumentOutOfRangeException(nameof(frame));
        ValidateUnit(direction, nameof(direction));
        var projected = new Vector2d(direction.Dot(frame.XAxis), direction.Dot(frame.YAxis));
        var length = projected.Length;
        if (!(Math.Abs(length - 1) <= AngularSlack))
            throw new ArgumentOutOfRangeException(nameof(direction), "The direction must lie in the receiving plane.");
        if (!TryGetProfileExtent(strip.Outer, projected * (1 / length), out var extent))
            throw new NotSupportedException("A strip profile segment could not be bounded.");
        var originLevel = direction.Dot(frame.Origin.OffsetFrom(default));
        var low = originLevel + extent.Min;
        var high = originLevel + extent.Max;
        if (!double.IsFinite(low) || !double.IsFinite(high))
            throw new ArithmeticException("The model-space extent exceeds double precision.");
        return ParameterInterval.FromEndpoints(low, high);
    }

    internal static bool TryGetProfileExtent(PlanarProfileLoop loop, Vector2d axis, out ParameterInterval extent)
    {
        extent = default;
        if (loop.Segments.IsEmpty)
            return false;
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var segment in loop.Segments)
        {
            if (!GussetGeometry3d.TryGetDirectionalExtent(segment, axis, out var minimum, out var maximum))
                return false;
            low = Math.Min(low, minimum);
            high = Math.Max(high, maximum);
        }
        extent = ParameterInterval.FromEndpoints(low, high);
        return true;
    }

    /// <summary>Splits an authored strip span at longitudinal defects wider than the tolerance.</summary>
    /// <param name="band">The finite longitudinal extent of the strip.</param>
    /// <param name="defects">The authored defect extents and transverse widths.</param>
    /// <param name="tolerance">A finite nonnegative width threshold for defects and surviving stretches.</param>
    /// <returns>The surviving stretches, in increasing order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A band, defect or tolerance is invalid.</exception>
    public static ImmutableArray<ParameterInterval> GetStripStretches(ParameterInterval band,
        ReadOnlySpan<PlateStripDefect> defects, double tolerance)
    {
        ValidateTolerance(tolerance);
        ValidateInterval(band, nameof(band));
        var cuts = new List<ParameterInterval>(defects.Length);
        foreach (var defect in defects)
        {
            ValidateInterval(defect.Along, nameof(defects));
            if (!(defect.Across >= 0 && double.IsFinite(defect.Across)))
                throw new ArgumentOutOfRangeException(nameof(defects), "A defect's transverse width must be finite and nonnegative.");
            if (defect.Across > tolerance)
                cuts.Add(defect.Along);
        }
        cuts.Sort(static (first, second) => first.Min.CompareTo(second.Min));

        var stretches = ImmutableArray.CreateBuilder<ParameterInterval>();
        var start = band.Min;
        foreach (var cut in cuts)
        {
            var end = Math.Min(cut.Min, band.Max);
            if (end - start > tolerance)
                stretches.Add(new(start, end));
            start = Math.Max(start, cut.Max);
        }
        if (band.Max - start > tolerance)
            stretches.Add(new(start, band.Max));
        return stretches.ToImmutable();

        static void ValidateInterval(ParameterInterval interval, string name)
        {
            if (!(double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && interval.Min <= interval.Max))
                throw new ArgumentOutOfRangeException(name, "The longitudinal extent must be finite and ordered.");
        }
    }
}
