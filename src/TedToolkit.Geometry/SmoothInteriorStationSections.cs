// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts JumpJet in blend/fillet_section/smooth_interior_plan.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal readonly record struct SmoothInteriorSectionRow(RoundedVector3d Value, RoundedVector3d HeightDerivative,
    RoundedVector3d HeightSecondDerivative)
{
    internal bool IsFinite => Value.IsFinite && HeightDerivative.IsFinite && HeightSecondDerivative.IsFinite;

    public static SmoothInteriorSectionRow operator -(SmoothInteriorSectionRow a, SmoothInteriorSectionRow b) =>
        new(a.Value - b.Value, a.HeightDerivative - b.HeightDerivative, a.HeightSecondDerivative - b.HeightSecondDerivative);
}

internal readonly record struct SmoothInteriorSectionJet(SmoothInteriorSectionRow Section, SmoothInteriorSectionRow StationFirst,
    SmoothInteriorSectionRow StationSecond);

internal readonly record struct SmoothInteriorJumpJet(SmoothInteriorSectionRow First, SmoothInteriorSectionRow Second);

internal sealed class SmoothInteriorStationSections(Point3d beforeOrigin, ImmutableArray<HomogeneousTaylorControl> before,
    Point3d afterOrigin, ImmutableArray<HomogeneousTaylorControl> after, bool hasCommonSection = false)
{
    internal bool HasCommonSection => hasCommonSection;

    internal bool TryRead(double height, out SmoothInteriorSectionJet left, out SmoothInteriorSectionJet right,
        out SmoothInteriorJumpJet jump)
    {
        left = default;
        right = default;
        jump = default;
        if (!BlendDefinitionCertificate.TryEvaluateMixedStationSection(beforeOrigin, before.AsSpan(), height, out left))
            return false;
        if (hasCommonSection)
        {
            // Both sides represent the same exact section. Subtracting the same
            // enclosure on its own would discard that dependence.
            right = left;
            return true;
        }
        if (!BlendDefinitionCertificate.TryEvaluateMixedStationSection(afterOrigin, after.AsSpan(), height, out right))
            return false;
        var first = right.StationFirst - left.StationFirst;
        var second = right.StationSecond - left.StationSecond;
        if (!first.IsFinite || !second.IsFinite)
            return false;
        jump = new(first, second);
        return true;
    }
}
