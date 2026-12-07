// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's develop/perforation.rs flat-hole mass properties. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A circular perforation's change to a sheet's mass properties at unit density.</summary>
/// <param name="RemovedVolume">The volume of the removed material in cubic model units.</param>
/// <param name="SurfaceAreaChange">The new hole wall area minus the area removed from both faces.</param>
/// <param name="Centroid">The removed material's centroid in world coordinates.</param>
/// <param name="InertiaDiagonal">The XX, YY and ZZ entries of the inertia tensor about the centroid.</param>
/// <param name="InertiaOffDiagonal">The YZ, ZX and XY entries of the inertia tensor about the centroid.</param>
public readonly record struct SheetHoleMass(double RemovedVolume, double SurfaceAreaChange, Point3d Centroid,
    Vector3d InertiaDiagonal, Vector3d InertiaOffDiagonal);

/// <summary>A refusal to measure or place a circular perforation.</summary>
public enum SheetPerforationRefusal
{
    /// <summary>The perforations were accepted.</summary>
    None,
    /// <summary>The thickness is nonpositive or nonfinite.</summary>
    Thickness,
    /// <summary>A circle has a nonfinite center or a nonpositive or nonfinite radius.</summary>
    Hole,
    /// <summary>Holes from two fields meet within the model clearance.</summary>
    Meet,
    /// <summary>A hole meets a region excluded from model cuts.</summary>
    KeepOut,
    /// <summary>The hole lies in no material region assigned to a panel.</summary>
    NoPanel,
    /// <summary>The assigned panel is curved or is absent from the fold.</summary>
    OnRoll,
    /// <summary>The hole crosses the end of a bend.</summary>
    AcrossBendEnd,
    /// <summary>More than one developed bend zone reaches the hole.</summary>
    TwoBends,
    /// <summary>The folded bend cannot place the perforation.</summary>
    Unreadable,
    /// <summary>The bent perforation has no positive finite volume.</summary>
    NoVolume,
}

public static partial class SheetLayout
{
    /// <summary>Measures the material removed by cylindrical perforations in a planar sheet.</summary>
    /// <param name="frame">The spatial frame of the first sheet face, with its Z axis directed into the material.</param>
    /// <param name="holes">The circles in the sheet frame's XY plane, in the requested output order.</param>
    /// <param name="thickness">The positive finite distance between the sheet faces.</param>
    /// <param name="masses">One result per input circle on success, or an empty array on refusal.</param>
    /// <param name="refusal">The reason the input could not be measured.</param>
    /// <returns>True when every perforation has a finite center and a positive finite radius and thickness.</returns>
    public static bool TryMeasureFlatHoles(Frame3d frame, ReadOnlySpan<ProfileCircle> holes, double thickness,
        out ImmutableArray<SheetHoleMass> masses, out SheetPerforationRefusal refusal)
    {
        masses = [];
        refusal = ValidatePerforations(holes, thickness);
        if (refusal != SheetPerforationRefusal.None)
            return false;
        var measured = ImmutableArray.CreateBuilder<SheetHoleMass>(holes.Length);
        foreach (var hole in holes)
            measured.Add(MeasureCylindricalHole(frame, hole, thickness));
        masses = measured.MoveToImmutable();
        return true;
    }

    private static SheetPerforationRefusal ValidatePerforations(ReadOnlySpan<ProfileCircle> holes, double thickness)
    {
        if (!(thickness > 0 && double.IsFinite(thickness)))
            return SheetPerforationRefusal.Thickness;
        foreach (var hole in holes)
            if (!IsReadablePerforation(hole))
                return SheetPerforationRefusal.Hole;
        return SheetPerforationRefusal.None;
    }

    private static bool IsReadablePerforation(ProfileCircle hole) =>
        hole.Radius > 0 && double.IsFinite(hole.Radius) && double.IsFinite(hole.Center.X) && double.IsFinite(hole.Center.Y);

    private static SheetHoleMass MeasureCylindricalHole(Frame3d frame, ProfileCircle hole, double thickness)
    {
        var radius = hole.Radius;
        var disk = Math.PI * radius * radius;
        var volume = disk * thickness;
        var transverse = volume * (3 * radius * radius + thickness * thickness) / 12;
        var axial = volume * radius * radius / 2;
        var center = frame.ToWorld(new Point3d(hole.Center.X, hole.Center.Y, thickness / 2));

        // Axisymmetry reduces the rotated inertia tensor to its transverse term and one outer product.
        var axis = frame.ZAxis;
        var delta = axial - transverse;
        return new(volume, Math.Tau * radius * thickness - 2 * disk, center,
            new(transverse + delta * axis.X * axis.X, transverse + delta * axis.Y * axis.Y, transverse + delta * axis.Z * axis.Z),
            new(delta * axis.Y * axis.Z, delta * axis.Z * axis.X, delta * axis.X * axis.Y));
    }
}
