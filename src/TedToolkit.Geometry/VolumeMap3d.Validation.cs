// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's surface/volume/assert_valid.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Failed geometry checks on one volume map.</summary>
[Flags]
public enum VolumeMapGeometryIssues
{
    /// <summary>The map passed the checks.</summary>
    None = 0,
    /// <summary>The bend, unbend, or twist axis has nonunit length.</summary>
    NonUnitAxis = 1,
    /// <summary>The starting radial direction has nonunit length.</summary>
    NonUnitRadialDirection = 2,
    /// <summary>The transverse direction has nonunit length.</summary>
    NonUnitTransverseDirection = 4,
    /// <summary>The frame fails the native scalar triple product bounds.</summary>
    InvalidFrame = 8,
    /// <summary>The neutral radius is below the singularity tolerance.</summary>
    NeutralRadiusBelowSingularityTolerance = 16,
    /// <summary>The bend or unbend singularity tolerance is below 10⁻⁵ model units.</summary>
    SingularityToleranceBelowZone = 32,
    /// <summary>The absolute twist period is below its stored minimum.</summary>
    TwistPeriodBelowMinimum = 64,
}

/// <summary>Geometry findings for a stage in a volume composition.</summary>
/// <param name="StageIndex">The zero-based index in application order.</param>
/// <param name="Issues">The failed checks on this stage.</param>
public readonly record struct VolumeMapGeometryFinding(int StageIndex, VolumeMapGeometryIssues Issues);

public abstract partial class VolumeMap3d
{
    private protected const double DefaultZoneTolerance = 1e-5;

    /// <summary>Checks the geometry of this map and each map in its composition.</summary>
    /// <returns>Only the stages with findings, in application order. An empty array means every stage passed.</returns>
    /// <remarks>The bend and unbend checks use the default model zone. The twist period check uses its stored
    /// minimum magnitude. Each finding identifies the stage that supplied the geometry.</remarks>
    public VolumeMapGeometryFinding[] CheckGeometry()
    {
        ReadOnlySpan<VolumeMap3d> stages = this is ComposedVolumeMap chain ? chain.Maps : [this];
        List<VolumeMapGeometryFinding>? findings = null;
        for (var index = 0; index < stages.Length; index++)
        {
            var issues = stages[index].CheckStageGeometry();
            if (issues != VolumeMapGeometryIssues.None)
                (findings ??= []).Add(new(index, issues));
        }
        return findings?.ToArray() ?? [];
    }

    private VolumeMapGeometryIssues CheckStageGeometry() => this switch
    {
        BendVolume bend => CheckFrame(bend.Frame) | CheckNeutral(bend.NeutralRadius, bend.SingularityTolerance),
        UnbendVolume unbend => CheckFrame(unbend.Frame) | CheckNeutral(unbend.NeutralRadius, unbend.SingularityTolerance),
        TwistVolume twist => CheckFrame(twist.Frame) | (Math.Abs(twist.PeriodDistance) >= twist.MinimumPeriodDistance
            ? VolumeMapGeometryIssues.None : VolumeMapGeometryIssues.TwistPeriodBelowMinimum),
        _ => VolumeMapGeometryIssues.None,
    };

    private static VolumeMapGeometryIssues CheckFrame(Frame3d frame)
    {
        var (radial, transverse, axis) = (frame.XAxis, frame.YAxis, frame.ZAxis);
        var issues = VolumeMapGeometryIssues.None;
        if (!(Math.Abs(axis.LengthSquared - 1) < EffectiveZero))
            issues |= VolumeMapGeometryIssues.NonUnitAxis;
        if (!(Math.Abs(radial.LengthSquared - 1) < EffectiveZero))
            issues |= VolumeMapGeometryIssues.NonUnitRadialDirection;
        if (!(Math.Abs(transverse.LengthSquared - 1) < EffectiveZero))
            issues |= VolumeMapGeometryIssues.NonUnitTransverseDirection;
        var triple = radial.Dot(transverse.Cross(axis));
        if (!(Math.Abs(triple) - 1 < EffectiveZero && triple - 1 < EffectiveZero))
            issues |= VolumeMapGeometryIssues.InvalidFrame;
        return issues;
    }

    private static VolumeMapGeometryIssues CheckNeutral(double radius, double singularityTolerance)
    {
        var issues = VolumeMapGeometryIssues.None;
        if (!(radius >= singularityTolerance))
            issues |= VolumeMapGeometryIssues.NeutralRadiusBelowSingularityTolerance;
        if (!(singularityTolerance >= DefaultZoneTolerance))
            issues |= VolumeMapGeometryIssues.SingularityToleranceBelowZone;
        return issues;
    }
}
