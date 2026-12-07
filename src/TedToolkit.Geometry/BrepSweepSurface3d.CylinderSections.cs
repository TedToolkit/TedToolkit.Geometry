// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained chart mapping in solidcore/src/surface/procedural_sweep/cylinder_section.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A screw wall section in a retained face's spline chart.</summary>
/// <param name="Curve">The clipped spatial isocurve.</param>
/// <param name="FaceParameters">The face's UV line over the same parameter interval.</param>
/// <param name="RadialDeviationBound">The model-space bound on the distance to the cylinder.</param>
public readonly record struct BrepScrewCylinderSection(BSplineCurve Curve, BSplineCurve2d FaceParameters, double RadialDeviationBound);

public sealed partial class BrepSweepSurface3d
{
    /// <summary>Intersects a retained screw wall rectangle with a full-turn cylinder.</summary>
    /// <param name="cylinder">The cylinder in the face's model coordinates, with its seam along the frame's X axis.</param>
    /// <param name="heights">The finite increasing heights in the cylinder frame.</param>
    /// <param name="tolerance">The finite positive distance allowed from the cylinder.</param>
    /// <param name="sections">The clipped spline sections with their face UV curves on success.</param>
    /// <returns>True when the screw and the retained spline can both be checked at the supplied tolerance.</returns>
    /// <remarks>The face's parameter rectangle bounds the result. Additional trim loops require a B-rep query.</remarks>
    /// <exception cref="ArgumentNullException">The cylinder is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The heights or tolerance is invalid.</exception>
    public bool TryIntersectScrewCylinder(CylinderSurface3d cylinder, ParameterInterval heights, double tolerance,
        out ImmutableArray<BrepScrewCylinderSection> sections)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        if (!(heights.Length > 0 && double.IsFinite(heights.Length)))
            throw new ArgumentOutOfRangeException(nameof(heights));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        sections = [];
        if (ScrewDefinition is not { } wall || !_placement.TryGetSimilarityScale(out var scale) ||
            !TryReadLocalCylinder(cylinder, scale, out var localCylinder))
            return false;

        var localTolerance = Math.BitDecrement(tolerance / scale);
        var localHeights = new ParameterInterval(heights.Min / scale, heights.Max / scale);
        if (!(localTolerance > 0 && double.IsFinite(localTolerance) &&
            localHeights.Length > 0 && double.IsFinite(localHeights.Length)) ||
            !wall.TryIntersectCylinder(localCylinder, localHeights, localTolerance, out var localSections))
            return false;

        var domain = Domain;
        var (angleAxis, angleDomain) = _swapped ? (_v, domain.V) : (_u, domain.U);
        var (profileAxis, profileDomain) = _swapped ? (_u, domain.U) : (_v, domain.V);
        var activeAngles = new ParameterInterval(angleAxis.Map(angleDomain.Min), angleAxis.Map(angleDomain.Max));
        var activeProfile = new ParameterInterval(profileAxis.Map(profileDomain.Min), profileAxis.Map(profileDomain.Max));
        var result = ImmutableArray.CreateBuilder<BrepScrewCylinderSection>();
        foreach (var section in localSections)
        {
            var profile = section.ProfileParameter;
            if (!activeProfile.Contains(profile))
                continue;
            var sourceFrom = Math.Max(activeAngles.Min, section.Curve.DomainStart);
            var sourceTo = Math.Min(activeAngles.Max, section.Curve.DomainEnd);
            if (!(sourceFrom < sourceTo))
                continue;
            var window = new ParameterInterval(sourceFrom, sourceTo);
            var first = angleDomain.Clamp(angleAxis.Invert(window.Min));
            var last = angleDomain.Clamp(angleAxis.Invert(window.Max));
            var across = profileDomain.Clamp(profileAxis.Invert(profile));
            var range = new ParameterInterval(first, last);
            var budget = ((RoundedInterval)tolerance - (RoundedInterval)scale * section.RadialDeviationBound).Low;
            if (!(range.Length > 0 && budget > 0))
                return false;
            var curve = _swapped ? NurbsForm.CreateIsoCurveAtU(across, range) : NurbsForm.CreateIsoCurveAtV(across, range);
            var expected = ReadPlacedSection(section.Curve.Extract(window), range, first > last);
            if (!CertifySectionCorrespondence(curve, expected, budget))
                return false;

            Point2d low = _swapped ? new(across, range.Min) : new(range.Min, across);
            Point2d high = _swapped ? new(across, range.Max) : new(range.Max, across);
            var trim = new BSplineCurve2d(1, [low, high], [range.Min, range.Min, range.Max, range.Max]);
            result.Add(new(curve, trim, tolerance));
        }
        sections = result.ToImmutable();
        return true;
    }

    private bool TryReadLocalCylinder(CylinderSurface3d source, double scale,
        [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out CylinderSurface3d? cylinder)
    {
        cylinder = null;
        var radius = source.Radius / scale;
        if (!(radius > 0 && double.IsFinite(radius)) ||
            !_placement.TryInverseTransform(source.Frame.Origin, out var origin) ||
            !_placement.TryInverseTransform(source.Frame.XAxis, out var x) ||
            !_placement.TryInverseTransform(source.Frame.YAxis, out var y) ||
            !Frame3d.TryCreate(origin, x, y, out var frame))
            return false;
        cylinder = new(frame, radius);
        return true;
    }

    private BSplineCurve ReadPlacedSection(BSplineCurve curve, ParameterInterval domain, bool reverse)
    {
        var mapped = (reverse ? curve.Reverse() : curve).Reparameterize(domain);
        if (_placement == Transform3d.Identity)
            return mapped;
        var controls = mapped.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = _placement.Transform(controls[i]);
        return new(mapped.Degree, controls, mapped.Knots, mapped.Weights);
    }

    private static bool CertifySectionCorrespondence(BSplineCurve actual, BSplineCurve expected, double tolerance)
    {
        // Parallel extrusion preserves pointwise differences. Reuse the outward
        // rational-net comparison on the two curves' shared parameter interval.
        var direction = new Vector3d(0, 0, 1);
        var a = BSplineSurface.CreateParameterizedExtrusion(actual, direction, new(0, 1));
        var b = BSplineSurface.CreateParameterizedExtrusion(expected, direction, new(0, 1));
        return a.CertifyCorrespondingForm(b, tolerance);
    }
}
