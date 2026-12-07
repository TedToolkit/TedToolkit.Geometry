// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the across-section branch of surface/extend/blend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private static CertifiedSurfaceBoundaryExtension ExtendBlend(ProceduralBlendSurface3d blend, Bounds2d domain,
        Bounds2d measure, SurfaceBoundarySides side, bool alongU, bool low, double distance) =>
        alongU == blend.ParameterMap.SwapAxes ? ExtendBlendSection(blend, domain, side, alongU, low, distance)
            : ExtendBlendSpine(blend, domain, measure, side, low, distance);

    private static CertifiedSurfaceBoundaryExtension ExtendBlendSection(ProceduralBlendSurface3d blend, Bounds2d domain,
        SurfaceBoundarySides side, bool alongU, bool low, double distance)
    {
        var order = blend.Definition switch
        {
            ChamferSurface3d => 0,
            CircularRoundSurface3d => 1,
            HighOrderRoundSurface3d high => high.Order,
            _ => throw new InvalidOperationException("Unknown procedural blend section."),
        };
        var spline = blend.NurbsForm;
        var result = ExtendSpline(spline, domain, domain, side, alongU, low, CertifiedSurfaceContinuation.Natural, distance);
        if (result.Status != CertifiedSurfaceExtensionStatus.Extended)
            return result;
        var grown = (BSplineSurface)result.Surface!;
        var knots = alongU ? spline.KnotsU : spline.KnotsV;
        var degree = alongU ? spline.DegreeU : spline.DegreeV;
        var boundary = SideCoordinate(domain, alongU, low);
        // Chebyshev growth uses the polynomial of the last span. The source's
        // full deviation certificate also bounds this span when there are interior knots.
        var interior = low ? knots[degree + 1] : knots[^(degree + 2)];
        var end = SideCoordinate(result.Domain, alongU, low);
        var map = blend.ParameterMap;
        var fixedSection = MapSection(boundary);
        var oldSection = fixedSection.Hull(MapSection(interior));
        var nextSection = fixedSection.Hull(MapSection(end));
        if (!oldSection.IsFinite || !nextSection.IsFinite)
            return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified, null, domain, domain);
        Interval thumbweight = default;
        if (blend.Definition is HighOrderRoundSurface3d highOrder)
        {
            var first = map.ToDefinition(blend.Domain.Min.X, blend.Domain.Min.Y).X;
            var last = map.ToDefinition(blend.Domain.Max.X, blend.Domain.Max.Y).X;
            if (!BlendSectionContinuation.TryGetThumbweight(highOrder, new(first, last), out thumbweight))
                return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified, null, domain, domain);
        }
        var sectionWeights = BlendSectionContinuation.GetSectionWeights(order, oldSection, nextSection, thumbweight);
        if (!(sectionWeights.Minimum > 0))
            return new(CertifiedSurfaceExtensionStatus.NonpositiveWeight, null, domain, domain);
        var sectionDegree = order <= 1 ? order + 1 : 3 * order + 1;
        var span = low ? ((Interval)interior).TightSubtract(boundary) : ((Interval)boundary).TightSubtract(interior);
        var outside = low ? ((Interval)boundary).TightSubtract(end) : ((Interval)end).TightSubtract(boundary);
        // Bound the denominator before storing the rounded continuation. The separate
        // construction error then covers the displacement to the stored controls.
        var weightFloor = spline.GetNaturalContinuationWeightFloor(alongU, low, end);
        var growth = BlendSectionContinuation.GetGrowth(sectionDegree, degree, outside.TightDivide(span),
            sectionWeights, spline.Weights, weightFloor);
        var bound = ((Interval)blend.FormDeviationBound).TightMultiply(growth).TightAdd(result.MaximumConstructionError).High;
        if (!double.IsFinite(bound))
            return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified, null, domain, domain);

        var continued = new ProceduralBlendSurface3d(blend.Definition, grown, Math.Max(bound, blend.FormDeviationBound), map,
            sectionContinuation: true);
        return result with { Surface = continued };

        Interval MapSection(double x) => ((Interval)x).TightMultiply(map.Scale.Y).TightAdd(map.Offset.Y);
    }
}
