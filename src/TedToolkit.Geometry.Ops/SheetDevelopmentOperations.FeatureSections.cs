// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable sheet perforation and bead section operations. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Measures the material removed by cylindrical perforations in a planar sheet.</summary>
    /// <param name="frame">The spatial frame of the first sheet face, with its Z axis directed into the material.</param>
    /// <param name="holes">The circles in the sheet frame's XY plane, in the requested output order.</param>
    /// <param name="thickness">The positive finite distance between the sheet faces.</param>
    /// <param name="masses">One portable result per input circle on success, or an empty array on refusal.</param>
    /// <param name="refusal">The reason the input could not be measured.</param>
    /// <returns>True when every perforation has a finite center and a positive finite radius and thickness.</returns>
    public static bool TryMeasureFlatHoles(FrameRecord frame, ReadOnlySpan<SheetHoleRecord> holes, double thickness,
        out ImmutableArray<SheetHoleMassRecord> masses, out SheetPerforationRefusal refusal)
    {
        masses = [];
        if (!SheetLayout.TryMeasureFlatHoles(FrameConverter.ToKernel(frame), ReadPerforationCircles(holes), thickness,
                out var measured, out refusal))
            return false;
        masses = WritePerforationMasses(measured);
        return true;
    }

    /// <summary>Measures the material removed by circular perforations after folding a developed sheet.</summary>
    /// <param name="fold">The spatial panel and bend evaluators produced by folding the sheet.</param>
    /// <param name="material">The material regions assigned to their panels in the flat sheet.</param>
    /// <param name="bends">The curved zones and cut tabs in the flat sheet.</param>
    /// <param name="holes">The circles in developed coordinates, in the requested output order.</param>
    /// <param name="thickness">The positive finite sheet thickness.</param>
    /// <param name="masses">The removed material properties in world coordinates, or an empty array on refusal.</param>
    /// <param name="refusal">The reason a perforation cannot be placed or measured.</param>
    /// <returns>True when every hole belongs to planar material or the admitted portion of a single bend.</returns>
    public static bool TryMeasureFoldedHoles(SheetFold fold, ReadOnlySpan<SheetPerforationMaterialRecord> material,
        ReadOnlySpan<SheetPerforationBendZoneRecord> bends, ReadOnlySpan<SheetHoleRecord> holes, double thickness,
        out ImmutableArray<SheetHoleMassRecord> masses, out SheetPerforationRefusal refusal)
    {
        masses = [];
        if (!SheetLayout.TryMeasureFoldedHoles(fold, ReadPerforationMaterial(material), ReadPerforationBends(bends),
                ReadPerforationCircles(holes), thickness, out var measured, out refusal))
            return false;
        masses = WritePerforationMasses(measured);
        return true;
    }

    private static ProfileCircle[] ReadPerforationCircles(ReadOnlySpan<SheetHoleRecord> holes)
    {
        var circles = new ProfileCircle[holes.Length];
        for (var i = 0; i < holes.Length; i++)
            circles[i] = new(ReadFlatPoint(holes[i].Center), holes[i].Radius);
        return circles;
    }

    private static ImmutableArray<SheetHoleMassRecord> WritePerforationMasses(ImmutableArray<SheetHoleMass> measured) =>
        [.. measured.Select(hole => new SheetHoleMassRecord(hole.RemovedVolume, hole.SurfaceAreaChange,
            new(hole.Centroid.X, hole.Centroid.Y, hole.Centroid.Z),
            new(hole.InertiaDiagonal.X, hole.InertiaDiagonal.Y, hole.InertiaDiagonal.Z),
            new(hole.InertiaOffDiagonal.X, hole.InertiaOffDiagonal.Y, hole.InertiaOffDiagonal.Z)))];

    /// <summary>Gets the four counterclockwise corners that a portable bead occupies in its panel's chart.</summary>
    /// <param name="bead">The planar bead's section and centerline.</param>
    /// <param name="thickness">The thickness of the material.</param>
    /// <param name="footprint">The four portable corners on success, or an empty array on refusal.</param>
    /// <param name="failure">The failed geometric check and its known dimensions.</param>
    /// <returns>True when the section and centerline admit the required crown and ramps.</returns>
    public static bool TryGetBeadFootprint(SheetBeadRecord bead, double thickness, out ImmutableArray<Coordinate2> footprint,
        out SheetBeadFailure failure)
    {
        footprint = [];
        if (!SheetLayout.TryGetBeadFootprint(ReadBead(bead), thickness, out var corners, out failure))
            return false;
        footprint = [.. corners.Select(WriteFlatPoint)];
        return true;
    }

    /// <inheritdoc cref="SheetLayout.TryGetBeadFlankAngle"/>
    public static bool TryGetBeadFlankAngle(double depth, double width, double crownWidth,
        out double angleRadians, out SheetBeadRefusal refusal) =>
        SheetLayout.TryGetBeadFlankAngle(depth, width, crownWidth, out angleRadians, out refusal);

    private static SheetBead ReadBead(SheetBeadRecord bead)
    {
        var (depth, width, angle, baseRadius, crownRadius, endLength) = bead.Section;
        return new(bead.Panel, ReadFlatPoint(bead.Start), ReadFlatPoint(bead.End), bead.FarSide,
            new(depth, width, angle, baseRadius, crownRadius, endLength));
    }
}
