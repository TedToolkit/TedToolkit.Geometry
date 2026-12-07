// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the linear section of SolidCore's blend/fillet_exact/rational.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents a ruled chamfer swept between two contact rails along an exact rational spine.</summary>
public sealed class RationalChamferPatch
{
    internal RationalChamferPatch(BSplineSurface surface, BSplineCurve spine, ExactRoundClass spineClass)
    {
        Surface = surface;
        Spine = spine;
        SpineClass = spineClass;
    }

    /// <summary>Gets the rational surface with U along the spine and V along the straight sections.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the intersection of the two signed offsets in the surface's U parameterization.</summary>
    public BSplineCurve Spine { get; }

    /// <summary>Gets the class of the offset intersection.</summary>
    public ExactRoundClass SpineClass { get; }

    /// <summary>Creates the contact curve on the first support in the spine's parameterization.</summary>
    public BSplineCurve CreateFirstRail() => Surface.CreateIsoCurveAtV(Surface.DomainV.Start);

    /// <summary>Creates the contact curve on the second support in the spine's parameterization.</summary>
    public BSplineCurve CreateSecondRail() => Surface.CreateIsoCurveAtV(Surface.DomainV.End);

    /// <summary>Creates a two-sided B-rep sheet bounded by both rails and the ends of the chamfer.</summary>
    /// <exception cref="ArithmeticException">The boundary cannot be represented at the available precision.</exception>
    public Brep ToBrep() => BrepPrimitives.CreateSplineStripSheet(Surface, null);
}

public static partial class ExactRoundBuilder
{
    internal static bool TryBuildExactRationalChamfer(ExactRoundContact first, ExactRoundContact second,
        RollingBallSpineSample start, RollingBallSpineSample middle, RollingBallSpineSample end, bool closed,
        double tolerance, [NotNullWhen(true)] out RationalChamferPatch? patch)
    {
        patch = null;
        var a = Math.Abs(first.CenterOffset);
        var b = Math.Abs(second.CenterOffset);
        if (!(a > 0 && double.IsFinite(a) && b > 0 && double.IsFinite(b)) ||
            !TryBuildRationalSpine(first, second, start, middle, end, closed, b, tolerance, allowNodal: true, extendNodal: false,
                out var spine, out var canal, out var kind) ||
            !ExactCanalCertificate.LiesOnOffsets(canal.Spine, canal.First, canal.Second) ||
            !TryBuildRationalStrip(canal, a, b, circular: false, tolerance, out var surface))
            return false;
        patch = new(surface, spine, kind);
        return true;
    }
}
