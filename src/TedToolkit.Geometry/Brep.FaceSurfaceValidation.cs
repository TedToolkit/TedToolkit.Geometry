// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts face tests 2, 22, 23, 27 and 28 in topology/brep/validation/assert_valid/face.rs.

namespace TedToolkit.Geometry;

/// <summary>Findings from checking a face's modeled surface rectangle.</summary>
[Flags]
public enum BrepFaceSurfaceIssues
{
    /// <summary>The rectangle and support passed the checks.</summary>
    None = 0,
    /// <summary>The rectangle extends beyond the support's natural parameter bounds.</summary>
    OutsideNaturalDomain = 1,
    /// <summary>A parameter span is nonfinite or no larger than the effective zero of 10⁻¹².</summary>
    InvalidParameterSpan = 2,
    /// <summary>The support over the rectangle meets the point degeneracy test.</summary>
    PointSized = 4,
    /// <summary>The support over the rectangle meets the curve degeneracy test.</summary>
    CurveSized = 8,
    /// <summary>The support could not be evaluated at the available precision.</summary>
    Unmeasured = 16,
    /// <summary>A natural pole lies on a trimmed face or edge without a corresponding vertex.</summary>
    UnmarkedPole = 32,
}

public sealed partial class Brep
{
    /// <summary>Checks the parameter rectangle and its geometric degeneration on a face's spline form.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="domain">An optional proposed rectangle. The default uses the face's modeled rectangle.</param>
    /// <param name="cancellationToken">Cancels the control and surface scans.</param>
    /// <returns>The applicable domain and degeneration findings.</returns>
    /// <remarks>Compares against the original spline form's knot bounds. Points outside only by the parameter
    /// tolerance are clamped to the support for sampling. Geometry checks require an ordered, contained rectangle.
    /// The degeneration tests use a quarter of the authored face tolerance, with the body tolerance used when it is zero.
    /// The point test uses the control net over the natural domain and surface samples over other domains.
    /// The curve test checks the sampled partials separately. Both findings can apply to the same rectangle.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceSurfaceIssues CheckFaceSurface(BrepFaceId face, Bounds2d? domain = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var surface = entity.NurbsForm;
        var natural = surface.ActiveSurfaceBounds;
        var bounds = domain ?? entity.ModeledDomain ?? entity.Surface.ActiveSurfaceBounds;
        const double effectiveZero = 1e-12;
        var issues = BrepFaceSurfaceIssues.None;
        if (!(bounds.Width > effectiveZero && bounds.Height > effectiveZero &&
              double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            issues |= BrepFaceSurfaceIssues.InvalidParameterSpan;
        if (!bounds.IsContainedBy(natural, effectiveZero))
            return issues | BrepFaceSurfaceIssues.OutsideNaturalDomain;
        if (!bounds.IsValid)
            return issues;

        var matchingBounds = natural.IsContainedBy(bounds, effectiveZero);
        var minimum = bounds.Min;
        var maximum = bounds.Max;
        minimum = new(Math.Clamp(minimum.X, natural.Min.X, natural.Max.X), Math.Clamp(minimum.Y, natural.Min.Y, natural.Max.Y));
        maximum = new(Math.Clamp(maximum.X, natural.Min.X, natural.Max.X), Math.Clamp(maximum.Y, natural.Min.Y, natural.Max.Y));
        try
        {
            var faceTolerance = entity.Tolerance > 0 ? entity.Tolerance : Tolerance;
            var (point, curve) = surface.CheckFaceSupportDegeneracy(new(minimum, maximum), matchingBounds,
                faceTolerance / 4, cancellationToken);
            if (point)
                issues |= BrepFaceSurfaceIssues.PointSized;
            if (curve)
                issues |= BrepFaceSurfaceIssues.CurveSized;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            issues |= BrepFaceSurfaceIssues.Unmeasured;
        }
        return issues;
    }
}
