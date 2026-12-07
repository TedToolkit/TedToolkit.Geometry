// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded analytic checks in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>Findings on the definition or parameter rectangle of an analytic surface.</summary>
[Flags]
public enum AnalyticSurfaceGeometryIssues
{
    /// <summary>The requested analytic checks passed.</summary>
    None = 0,
    /// <summary>At least one domain axis has nonpositive or nonfinite width.</summary>
    InvalidDomain = 1,
    /// <summary>The radius or cone's reference radius is invalid for its surface kind.</summary>
    InvalidRadius = 2,
    /// <summary>The torus tube radius is nonpositive or nonfinite.</summary>
    InvalidTubeRadius = 4,
    /// <summary>The cone's half angle is outside its supported range.</summary>
    InvalidConeAngle = 8,
    /// <summary>At least one cone end section has negative signed radius.</summary>
    NegativeConeEndRadius = 16,
    /// <summary>The cone apex lies strictly inside the height interval.</summary>
    InteriorConeApex = 32,
    /// <summary>The angular sweep spans more than one turn.</summary>
    SweepTooWide = 64,
    /// <summary>A cylindrical sweep endpoint lies outside the allowed range of minus one turn to one turn.</summary>
    CylinderSweepOutsideTurn = 128,
    /// <summary>The sphere latitude spans more than half a turn or the torus tube spans more than one turn.</summary>
    MeridianTooWide = 256,
    /// <summary>A periodic representative of the negative meridian pole or spindle apex is inside the domain.</summary>
    NegativeMeridianPoleInside = 512,
    /// <summary>A periodic representative of the positive meridian pole or spindle apex is inside the domain.</summary>
    PositiveMeridianPoleInside = 1024,
    /// <summary>The torus tube phase is nonfinite or cannot be represented in the chart.</summary>
    InvalidTubePhase = 2048,
}

public readonly partial record struct AnalyticFaceChart
{
    /// <summary>Checks the definition and bounds of a cylinder, cone, sphere, torus, or placed revolution.</summary>
    /// <returns>The findings in the original analytic rectangle.</returns>
    /// <remarks>The angular axes are in radians. Cone heights and revolution profile parameters retain their units.
    /// Angular endpoint allowances are one ten-thousandth of a degree. Poles and apexes may lie on a boundary.</remarks>
    /// <exception cref="NotSupportedException">The label does not provide one of the supported analytic definitions.</exception>
    public AnalyticSurfaceGeometryIssues CheckGeometry() => AnalyticSurfaceValidation.CheckChart(Label, Domain);
}

internal static class AnalyticSurfaceValidation
{
    private const double EffectiveZero = 1e-12;
    private const double AngularSlack = 1e-4 * (Math.PI / 180);

    internal static AnalyticSurfaceGeometryIssues CheckDefinition(IBrepFaceLabel? label)
    {
        var issues = AnalyticSurfaceGeometryIssues.None;
        switch (label)
        {
            case CylinderFaceLabel cylinder when !Positive(cylinder.Radius):
            case SphereFaceLabel sphere when !Positive(sphere.Radius):
                issues |= AnalyticSurfaceGeometryIssues.InvalidRadius;
                break;
            case ConeFaceLabel cone:
                if (!double.IsFinite(cone.RadiusAtOrigin))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidRadius;
                if (!(Math.Abs(cone.HalfAngleRadians) < Math.PI / 2))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidConeAngle;
                break;
            case TorusFaceLabel torus:
                if (!Positive(torus.MajorRadius))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidRadius;
                if (!Positive(torus.MinorRadius))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidTubeRadius;
                if (!(Math.Abs(torus.TubeStartRadians) <= Math.Tau))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidTubePhase;
                break;
        }
        return issues;
    }

    internal static AnalyticSurfaceGeometryIssues CheckChart(IBrepFaceLabel label, Bounds2d domain)
    {
        if (label is not (CylinderFaceLabel or ConeFaceLabel or SphereFaceLabel or TorusFaceLabel or RevolutionFaceLabel))
            throw new NotSupportedException("The label does not provide a supported analytic chart.");
        var issues = CheckDefinition(label);
        if (!Positive(domain.Width) || !Positive(domain.Height))
            return issues | AnalyticSurfaceGeometryIssues.InvalidDomain;

        var sweep = label is RevolutionFaceLabel { Revolution.ProfileParameterFirst: true } ? domain.V : domain.U;
        if (sweep.Length > Math.Tau + AngularSlack)
            issues |= AnalyticSurfaceGeometryIssues.SweepTooWide;

        switch (label)
        {
            case CylinderFaceLabel:
                if (sweep.Min < -Math.Tau - AngularSlack || sweep.Max > Math.Tau + AngularSlack)
                    issues |= AnalyticSurfaceGeometryIssues.CylinderSweepOutsideTurn;
                break;
            case ConeFaceLabel cone when (issues &
                (AnalyticSurfaceGeometryIssues.InvalidRadius | AnalyticSurfaceGeometryIssues.InvalidConeAngle)) == 0:
                var slope = Math.Tan(cone.HalfAngleRadians);
                var height = domain.V;
                var low = Math.FusedMultiplyAdd(height.Min, slope, cone.RadiusAtOrigin);
                var high = Math.FusedMultiplyAdd(height.Max, slope, cone.RadiusAtOrigin);
                if (!double.IsFinite(low) || !double.IsFinite(high))
                    issues |= AnalyticSurfaceGeometryIssues.InvalidRadius;
                else if (Math.Min(low, high) < -EffectiveZero)
                    issues |= AnalyticSurfaceGeometryIssues.NegativeConeEndRadius;
                if (Math.Abs(cone.HalfAngleRadians) > EffectiveZero * (Math.PI / 180))
                {
                    var apex = -cone.RadiusAtOrigin / slope;
                    if (apex - height.Min > EffectiveZero && height.Max - apex > EffectiveZero)
                        issues |= AnalyticSurfaceGeometryIssues.InteriorConeApex;
                }
                break;
            case SphereFaceLabel:
                if (domain.Height > Math.PI + AngularSlack)
                    issues |= AnalyticSurfaceGeometryIssues.MeridianTooWide;
                issues |= ReadMeridianPoles(domain.V, positivePole: Math.PI / 2);
                break;
            case TorusFaceLabel torus:
                if (domain.Height > Math.Tau + AngularSlack)
                    issues |= AnalyticSurfaceGeometryIssues.MeridianTooWide;
                if ((issues & (AnalyticSurfaceGeometryIssues.InvalidRadius | AnalyticSurfaceGeometryIssues.InvalidTubeRadius |
                     AnalyticSurfaceGeometryIssues.InvalidTubePhase)) == 0 && torus.MajorRadius < torus.MinorRadius)
                {
                    var shifted = new ParameterInterval(domain.Min.Y + torus.TubeStartRadians, domain.Max.Y + torus.TubeStartRadians);
                    var pole = Math.PI / 2 + Math.Asin(torus.MajorRadius / torus.MinorRadius);
                    issues |= ReadMeridianPoles(shifted, pole);
                }
                break;
        }
        return issues;
    }

    private static AnalyticSurfaceGeometryIssues ReadMeridianPoles(ParameterInterval domain, double positivePole)
    {
        var issues = AnalyticSurfaceGeometryIssues.None;
        if (ContainsInteriorPole(-positivePole))
            issues |= AnalyticSurfaceGeometryIssues.NegativeMeridianPoleInside;
        if (ContainsInteriorPole(positivePole))
            issues |= AnalyticSurfaceGeometryIssues.PositiveMeridianPoleInside;
        return issues;

        bool ContainsInteriorPole(double pole) =>
            domain.ContainsPeriodic(pole, Math.Tau, out var match, AngularSlack) &&
            Math.Abs(match.DistanceToMin) > AngularSlack && Math.Abs(match.DistanceToMax) > AngularSlack;
    }

    private static bool Positive(double value) => value > 0 && double.IsFinite(value);
}
