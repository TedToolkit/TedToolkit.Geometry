// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SectionShape and plane_section from SolidCore.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Describes a plane section that cannot serve as a regular conic spine.</summary>
public enum RoundSectionRefusal
{
    /// <summary>The plane misses the real quadric.</summary>
    Empty,
    /// <summary>The section consists of one or two straight lines.</summary>
    Lines,
    /// <summary>The surface supplies no usable quadratic form in this plane.</summary>
    NoQuadraticForm,
    /// <summary>The section collapses to a single point.</summary>
    Point,
}

/// <summary>The measured quadratic form where an exact conic section was refused.</summary>
/// <param name="Reason">The shape of the unusable section.</param>
/// <param name="QuadraticScale">The largest absolute principal quadratic coefficient.</param>
/// <param name="Discriminant">The line-pair discriminant when one principal coefficient vanishes.</param>
/// <param name="CenteredValue">The value at the conic center when both coefficients are nonzero.</param>
public readonly record struct RoundSectionFailure(RoundSectionRefusal Reason, double QuadraticScale,
    double? Discriminant = null, double? CenteredValue = null);

public static partial class ExactRoundBuilder
{
    /// <summary>Intersects a plane with the sphere, cylinder or double cone supporting an exact round spine.</summary>
    /// <param name="plane">The cutting plane with a normal that can be unitized at the geometry tolerance.</param>
    /// <param name="support">The analytic support surface, extended beyond its face trims.</param>
    /// <param name="curve">The regular ellipse, positive hyperbola branch or parabola in its usual parameter domain.</param>
    /// <param name="failure">The measured geometric refusal, or null on success or when the arithmetic is unrepresentable.</param>
    /// <returns>True when the section has a finite managed conic representation.</returns>
    public static bool TryGetSpineSection(Plane3d plane, ISurface3d support, [NotNullWhen(true)] out ICurve3d? curve,
        out RoundSectionFailure? failure)
    {
        ArgumentNullException.ThrowIfNull(support);
        curve = null;
        failure = null;
        if (!plane.Origin.IsFinite || !plane.Normal.TryUnitize(out _))
            return false;
        if (!TryReadRevolvedSupport(support, out var source) ||
            source.Kind is not (BlendSupportKind.Cylinder or BlendSupportKind.Cone or BlendSupportKind.Sphere))
        {
            failure = new(RoundSectionRefusal.NoQuadraticForm, 0);
            return false;
        }
        if (!TryOffsetQuadric(source, 0, 0, out var quadric, out _) ||
            !TryReadCanalSection(plane, quadric, out var section, out failure) ||
            !section.First.TryNormalizeDirection(out var x) || !section.Second.TryNormalizeDirection(out var y) ||
            !Frame3d.TryCreate(section.Origin, x, y, out var frame))
            return false;
        var a = section.First.Length;
        var b = section.Second.Length;
        if (section.Kind == CanalSectionKind.Parabola)
        {
            var focal = .25 / a;
            if (!(focal > 0 && double.IsFinite(focal)))
                return false;
            curve = new Parabola3d(frame, focal);
        }
        else
            curve = section.Kind == CanalSectionKind.Ellipse ? new Ellipse3d(frame, a, b) : new Hyperbola3d(frame, a, b);
        return true;
    }
}
