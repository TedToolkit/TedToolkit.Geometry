// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Surface::extended_by_distance_at and offset_extended in surface/extend.rs.

namespace TedToolkit.Geometry;

/// <summary>A boundary extension of a trimmed support with the domains and evidence in its result chart.</summary>
/// <param name="Status">The extension outcome.</param>
/// <param name="Surface">The extended support, or the source below parameter resolution.</param>
/// <param name="Domain">The rectangle after extension, expressed in the returned chart.</param>
/// <param name="SourceDomain">The original rectangle expressed in the result chart.</param>
/// <param name="Length">The proved across-side length on success.</param>
/// <param name="MaximumSourceError">The bound over the source rectangle on the measured support.</param>
/// <param name="MaximumConstructionError">The bound over the extension on the measured support.</param>
/// <param name="WorkableDistance">A shorter distance available on a refusal.</param>
/// <param name="SourceSplineForm">The map from the original chart when the analytic support was converted to a spline.</param>
/// <param name="LengthMeasuredOnBasis">Whether length and error bounds refer to the basis of the offset support.</param>
public readonly record struct CertifiedSurfaceBoundaryExtension(CertifiedSurfaceExtensionStatus Status,
    ISurface3d? Surface, Bounds2d Domain, Bounds2d SourceDomain, SurfaceSideLength? Length = null,
    double MaximumSourceError = 0, double MaximumConstructionError = 0, double? WorkableDistance = null,
    SurfaceSplineForm? SourceSplineForm = null, bool LengthMeasuredOnBasis = false);

/// <summary>Extends spline, analytic, or offset supports at the side of a bounded parameter rectangle.</summary>
public static partial class CertifiedSurfaceExtensions
{
    /// <summary>Extends one boundary by a certified isocurve length in model units.</summary>
    /// <param name="surface">The support to extend.</param>
    /// <param name="domain">The source rectangle in the support's chart, with angles in radians.</param>
    /// <param name="distance">The finite positive distance to add.</param>
    /// <param name="side">The single side to extend.</param>
    /// <param name="continuation">The continuation at the side.</param>
    /// <param name="measurementDomain">An optional contained rectangle sharing the extended side. For spline continuations
    /// its transverse midpoint selects the measured isocurve. An analytic widening uses the source rectangle's midpoint.</param>
    /// <returns>The extended support and its length certificate, or the geometric reason the extension stopped.</returns>
    /// <remarks>Natural widening retains the analytic support. Offset extension measures its basis and preserves the
    /// signed offset distance. Procedural continuation measures the stored spline form. Along the spine it requires
    /// a cubic form with the full section in V. Spline continuation requires the extended side to be at an active knot boundary.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, side, continuation, or a rectangle is invalid.</exception>
    /// <exception cref="ArgumentException">A spline boundary cannot be continued without moving its existing knots.</exception>
    public static CertifiedSurfaceBoundaryExtension ExtendBoundaryByCertifiedDistance(this ISurface3d surface,
        Bounds2d domain, double distance, SurfaceBoundarySides side,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, Bounds2d? measurementDomain = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (continuation is < CertifiedSurfaceContinuation.Natural or > CertifiedSurfaceContinuation.Curvature)
            throw new ArgumentOutOfRangeException(nameof(continuation));
        var alongU = side switch
        {
            SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU => true,
            SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV => false,
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };
        if (!(domain.Width > 0 && domain.Height > 0 && double.IsFinite(domain.MaximumLength) && domain.IsBounded))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var atStart = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var extent = alongU ? domain.U : domain.V;
        var edge = atStart ? extent.Min : extent.Max;
        var measure = measurementDomain ?? domain;
        if (!(domain.Contains(measure.Min) && domain.Contains(measure.Max) && measure.IsValid && measure.IsBounded) ||
            SideCoordinate(measure, alongU, atStart) != edge)
            throw new ArgumentOutOfRangeException(nameof(measurementDomain));

        var basis = surface;
        var offsets = new List<double>();
        while (basis is OffsetSurface3d offset)
        {
            offsets.Add(offset.Distance);
            basis = offset.Basis;
        }

        var result = basis switch
        {
            BSplineSurface spline => ExtendSpline(spline, domain, measure, side, alongU, atStart, continuation, distance),
            ProceduralBlendSurface3d blend => ExtendBlend(blend, domain, measure, side, alongU, atStart, distance),
            _ => ExtendAnalytic(basis, domain, measure, side, alongU, atStart, continuation, distance),
        };
        if (result.Status == CertifiedSurfaceExtensionStatus.BelowParameterResolution)
            return new(result.Status, surface, domain, domain);
        if (offsets.Count == 0 || result.Surface is null)
            return result;
        var extended = result.Surface;
        for (var i = offsets.Count - 1; i >= 0; i--)
            extended = new OffsetSurface3d(extended, offsets[i]);
        return result with { Surface = extended, LengthMeasuredOnBasis = true };
    }

    private static CertifiedSurfaceBoundaryExtension ExtendSpline(BSplineSurface spline, Bounds2d domain, Bounds2d measure,
        SurfaceBoundarySides side, bool alongU, bool atStart, CertifiedSurfaceContinuation mode, double distance,
        SurfaceSplineForm? form = null)
    {
        var active = ReadSplineDomain(spline);
        if (!active.Contains(domain.Min) || !active.Contains(domain.Max) ||
            SideCoordinate(active, alongU, atStart) != SideCoordinate(domain, alongU, atStart))
            throw new ArgumentException("The source rectangle must be inside the spline domain and share the named side.", nameof(domain));
        var extended = spline.ExtendBoundaryByCertifiedDistance(distance, side, mode, measure);
        if (extended.Status != CertifiedSurfaceExtensionStatus.Extended)
            return new(extended.Status, extended.Surface, domain, domain, WorkableDistance: extended.WorkableDistance);
        var result = extended.Surface!;
        var boundary = SideCoordinate(ReadSplineDomain(result), alongU, atStart);
        return new(extended.Status, result, WidenDomain(domain, alongU, atStart, boundary), domain, extended.Length,
            extended.MaximumSourceError, extended.MaximumConstructionError!.Value, SourceSplineForm: form);
    }

    private static Bounds2d ReadSplineDomain(BSplineSurface spline) =>
        new(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);

    private static double SideCoordinate(Bounds2d domain, bool alongU, bool atStart) => alongU
        ? (atStart ? domain.Min.X : domain.Max.X)
        : (atStart ? domain.Min.Y : domain.Max.Y);

    private static Bounds2d WidenDomain(Bounds2d domain, bool alongU, bool atStart, double boundary)
    {
        var range = alongU ? domain.U : domain.V;
        var widened = atStart ? new ParameterInterval(boundary, range.Max) : new ParameterInterval(range.Min, boundary);
        return alongU ? new(widened, domain.V) : new(domain.U, widened);
    }
}
