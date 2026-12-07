// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the representation checks in surface/surface/assert_valid.rs::surf_of_extrusion_assert_valid.

namespace TedToolkit.Geometry;

/// <summary>The sampled agreement between a linear extrusion and its spline representation.</summary>
/// <param name="Issues">The failed representation checks.</param>
/// <param name="MaximumGap">The largest sampled point distance in model units, or null if the rectangles differ.</param>
/// <param name="AtAnalyticParameters">The authored parameter pair of the largest sampled distance.</param>
public readonly record struct LinearExtrusionParameterizationCheck(LinearExtrusionGeometryIssues Issues,
    double? MaximumGap = null, Point2d? AtAnalyticParameters = null);

public sealed partial class LinearExtrusionSplineForm
{
    /// <summary>Checks a spline against the original extrusion using this form's parameter maps.</summary>
    /// <param name="spline">A candidate in the same spline chart and axis order, or null to use this form's spline.</param>
    /// <param name="cancellationToken">Cancels during knot and sample comparisons.</param>
    /// <returns>Representation findings and the largest sampled position difference.</returns>
    /// <remarks>Compares the active rectangle and profile knots. A four-by-four grid in authored coordinates
    /// checks parameter round trips at a range-scaled tolerance and model-space point agreement to 10⁻⁶.</remarks>
    /// <exception cref="ArithmeticException">A sampled distance exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public LinearExtrusionParameterizationCheck CheckParameterization(BSplineSurface? spline = null,
        CancellationToken cancellationToken = default) =>
        _extrusion.CheckSplineRepresentation(AnalyticDomain, spline ?? Spline,
            SwapsAxes ? Spline.KnotsV : Spline.KnotsU, cancellationToken, this);
}

public sealed partial class LinearExtrusionSurface3d
{
    internal LinearExtrusionParameterizationCheck CheckSplineRepresentation(Bounds2d domain, BSplineSurface candidate,
        ReadOnlySpan<double> expectedKnots, CancellationToken cancellationToken, LinearExtrusionSplineForm? form = null)
    {
        const double effectiveZero = 1e-12;
        const double pointTolerance = 1e-6;
        cancellationToken.ThrowIfCancellationRequested();
        var bounds = candidate.ActiveSurfaceBounds;
        var expectedBounds = form?.SplineDomain ?? domain;
        if (!bounds.IsContainedBy(expectedBounds, effectiveZero) || !expectedBounds.IsContainedBy(bounds, effectiveZero))
            return new(LinearExtrusionGeometryIssues.SplineDomain);

        var profileKnots = form is { SwapsAxes: true } ? candidate.KnotsV : candidate.KnotsU;
        var issues = LinearExtrusionGeometryIssues.None;
        if (!expectedKnots.IsEmpty && !SplineKnots.HasSameLayout(expectedKnots, profileKnots, cancellationToken))
            issues |= LinearExtrusionGeometryIssues.SplineGeneratorKnots;

        var toleranceU = effectiveZero * (1 + domain.Width);
        var toleranceV = effectiveZero * (1 + domain.Height);
        var maximum = -1d;
        var witness = default(Point2d);
        for (var u = 0; u < 4; u++)
            for (var v = 0; v < 4; v++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var authored = new Point2d(domain.U.Evaluate(u / 3d), domain.V.Evaluate(v / 3d));
                var mapped = form?.ToSplineParameters(authored) ?? authored;
                if (form is not null)
                {
                    var restored = form.ToAnalyticParameters(mapped);
                    if (Math.Abs(restored.X - authored.X) > toleranceU || Math.Abs(restored.Y - authored.Y) > toleranceV)
                        issues |= LinearExtrusionGeometryIssues.SplineParameterRoundTrip;
                }

                var expected = Evaluate(authored.X, authored.Y);
                var bounded = bounds.Clamp(mapped);
                var actual = candidate.Evaluate(bounded.X, bounded.Y);
                var gap = actual.OffsetFrom(expected).Length;
                if (!double.IsFinite(gap))
                    throw new ArithmeticException("The sample gap exceeds the finite range.");
                if (gap > maximum)
                    (maximum, witness) = (gap, authored);
                if (gap > pointTolerance)
                {
                    issues |= LinearExtrusionGeometryIssues.SplinePoint;
                    if (form is null)
                        return new(issues, maximum, witness);
                }
            }
        return new(issues, maximum, witness);
    }
}
