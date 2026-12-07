// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts enclose_mass_properties in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The first input interval that exceeded its target width.</summary>
/// <param name="MomentPowers">The moment powers, or null for surface area. Degree zero denotes volume.</param>
/// <param name="StopReason">Why refinement of the input ended.</param>
public readonly record struct BrepMassEnclosureLimit(BrepMomentPowers? MomentPowers, BrepVolumeEnclosureStop StopReason);

/// <summary>Certified geometric mass properties at unit density.</summary>
/// <param name="SurfaceArea">Unsigned face area in square model units.</param>
/// <param name="Volume">Positive geometric volume, equal to mass at unit density.</param>
/// <param name="Centroid">The enclosure of the centroid in world coordinates.</param>
/// <param name="MomentsOfInertia">The X, Y and Z intervals for axial inertia about the world origin.</param>
/// <param name="ProductsOfInertia">The signed YZ, ZX and XY integrals about the world origin.</param>
/// <param name="MomentCenter">The model-space point used to center the moment integrals.</param>
/// <param name="FirstUnreached">The first input enclosure that exceeded its target, if any.</param>
/// <param name="Bisections">The total number of subdivisions across the face and closure refinements.</param>
public readonly record struct BrepMassPropertiesEnclosure(BrepAreaEnclosure SurfaceArea, BrepVolumeEnclosure Volume,
    Bounds3d Centroid, Bounds3d MomentsOfInertia, Bounds3d ProductsOfInertia, Point3d MomentCenter,
    BrepMassEnclosureLimit? FirstUnreached, int Bisections);

public sealed partial class Brep
{
    private static readonly BrepMomentPowers[] MassEnclosurePowers =
        [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), new(2, 0, 0), new(0, 2, 0), new(0, 0, 2),
            new(0, 1, 1), new(1, 0, 1), new(1, 1, 0)];

    /// <summary>Encloses the area, volume, centroid and world-origin inertia at unit density.</summary>
    /// <param name="relativeWidth">The positive fraction of each input measure's scale requested as its width.</param>
    /// <param name="enclosure">The certified intervals and the first input interval that exceeded its target.</param>
    /// <param name="cancellationToken">Cancels the geometry scans and refinement.</param>
    /// <returns>True for a supported closed manifold with volume proved positive and finite bounds for all properties.</returns>
    /// <remarks>Only the geometric material boundary contributes. First and second moments use the volume upper
    /// bound and the body box's half diagonal to set their scale. The final interval widths include the error
    /// propagated through the centroid division and the shift of inertia to the origin.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The requested fraction is nonpositive or NaN.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetMassPropertiesEnclosure(double relativeWidth, out BrepMassPropertiesEnclosure enclosure,
        CancellationToken cancellationToken = default)
    {
        if (!(relativeWidth > 0))
            throw new ArgumentOutOfRangeException(nameof(relativeWidth));
        enclosure = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (_faces.Length == 0 || !IsManifoldSolid || !TryReadVolumeSenses(out var signs))
            return false;

        Bounds3d bounds;
        try
        {
            bounds = GetBounds();
        }
        catch (ArithmeticException)
        {
            return false;
        }
        if (!bounds.IsBounded ||
            !TryEncloseArea(default, allFaces: true, relativeWidth, relative: true, out var area, cancellationToken) ||
            !TryEncloseVolumeWidth(relativeWidth, relative: true, out var measuredVolume, cancellationToken) ||
            !(measuredVolume.Enclosure.Lower > 0))
            return false;

        var center = bounds.Midpoint;
        var halfDiagonal = Difference(new(bounds.Max), new(bounds.Min)).ScaledLength().TightDivide(2);
        if (!halfDiagonal.IsFinite)
            return false;
        var volume = new Interval(measuredVolume.Enclosure.Lower, measuredVolume.Enclosure.Upper);
        var width1 = ScaleWidth(ScaleWidth(relativeWidth, volume.High).Low, halfDiagonal.Low).Low;
        var width2 = ScaleWidth(width1, halfDiagonal.Low).Low;
        var steps = area.Bisections + measuredVolume.Bisections;
        BrepMassEnclosureLimit? shortfall = null;
        if (area.StopReason != BrepAreaEnclosureStop.Reached)
            shortfall = new(null, area.StopReason == BrepAreaEnclosureStop.Budget
                ? BrepVolumeEnclosureStop.Budget : BrepVolumeEnclosureStop.Exhausted);
        else if (measuredVolume.StopReason != BrepVolumeEnclosureStop.Reached)
            shortfall = new(default(BrepMomentPowers), measuredVolume.StopReason);

        var moments = new Interval[MassEnclosurePowers.Length];
        for (var i = 0; i < moments.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var powers = MassEnclosurePowers[i];
            if (!TryEncloseProjectedMoment(powers, center, i < 3 ? width1 : width2, signs, out var result, cancellationToken))
                return false;
            if (result.StopReason != BrepVolumeEnclosureStop.Reached)
                shortfall ??= new(powers, result.StopReason);
            moments[i] = new(result.Lower, result.Upper);
            steps += result.Bisections;
        }

        var c = new[] { center.X, center.Y, center.Z };
        var centroid = Box(Centroid(0), Centroid(1), Centroid(2));
        var xx = Raw(3, 0, 0);
        var yy = Raw(4, 1, 1);
        var zz = Raw(5, 2, 2);
        var inertia = Box(yy.TightAdd(zz), zz.TightAdd(xx), xx.TightAdd(yy));
        var products = Box(Raw(6, 1, 2), Raw(7, 2, 0), Raw(8, 0, 1));
        if (!(centroid.IsBounded && inertia.IsBounded && products.IsBounded))
            return false;
        enclosure = new(area, measuredVolume.Enclosure, centroid, inertia, products, center, shortfall, steps);
        return true;

        Interval Centroid(int axis) => ((Interval)c[axis]).TightAdd(moments[axis].TightDivide(volume));

        // Shift centred second moments only after enclosing all their factors.
        Interval Raw(int index, int a, int b) => moments[index].TightAdd(moments[b].TightMultiply(c[a]))
            .TightAdd(moments[a].TightMultiply(c[b])).TightAdd(((Interval)c[a]).TightMultiply(c[b]).TightMultiply(volume));

        static Bounds3d Box(Interval x, Interval y, Interval z) => x.IsFinite && y.IsFinite && z.IsFinite
            ? new(new(x.Low, y.Low, z.Low), new(x.High, y.High, z.High)) : Bounds3d.Empty;
    }
}
