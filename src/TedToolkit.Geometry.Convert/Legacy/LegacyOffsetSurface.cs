// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the archived offset and its basis selection in surface/offset_surface.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>An archived offset whose original and extended surfaces retain their parameter domains.</summary>
public sealed class LegacyOffsetSurface : ISurface3d
{
    private readonly Bounds2d _basisDomain;
    private readonly Bounds2d _extendedDomain;

    internal LegacyOffsetSurface(ISurface3d basis, Bounds2d basisDomain, double distance, bool allowExtension,
        bool periodicU, bool periodicV, ISurface3d? extendedBasis, Bounds2d extendedDomain)
    {
        Basis = basis;
        _basisDomain = basisDomain;
        Distance = distance;
        AllowsExtension = allowExtension;
        PeriodicU = periodicU;
        PeriodicV = periodicV;
        ExtendedBasis = extendedBasis;
        _extendedDomain = extendedDomain;
    }

    /// <summary>Gets the original surface stored in the offset record.</summary>
    public ISurface3d Basis { get; }

    /// <summary>Gets the archived signed distance in model units.</summary>
    public double Distance { get; }

    /// <summary>Gets whether evaluation beyond the stored domains may extend the selected basis.</summary>
    public bool AllowsExtension { get; }

    /// <summary>Gets the recorded periodicity flag in U.</summary>
    public bool PeriodicU { get; }

    /// <summary>Gets the recorded periodicity flag in V.</summary>
    public bool PeriodicV { get; }

    /// <summary>Gets the continuation surface stored in the archive, if present.</summary>
    public ISurface3d? ExtendedBasis { get; }

    /// <summary>Gets the natural domain of the stored continuation or original basis.</summary>
    public Bounds2d Domain => ExtendedBasis is null ? _basisDomain : _extendedDomain;

    /// <inheritdoc/>
    /// <exception cref="ArithmeticException">The normal or combined offset distance is undefined.</exception>
    public Point3d Evaluate(double u, double v)
    {
        var (basis, uv, domain, distance) = SelectBasis(new(u, v));
        if (distance == 0)
            return LegacySurfaceEvaluation.EvaluatePoint(basis, uv, domain);
        var (point, du, dv) = LegacySurfaceEvaluation.EvaluateFirst(basis, uv, domain, SplineKnotSide.Right);
        var cross = ScaledVector3d.From(du).Cross(ScaledVector3d.From(dv));
        var length = cross.Length;
        if (length.ToDouble() < 1e-12 && LegacySurfaceEvaluation.ReadRuledBasis(basis) is BSplineSurface spline &&
            spline.ActiveSurfaceBounds.Contains(uv) &&
            spline.TryEvaluateNormal(uv.X, uv.Y, out var limit, SplineKnotSide.Right, SplineKnotSide.Right))
            return OffsetSurface3d.Displace(point, ScaledVector3d.From(limit), ScaledNumber.From(distance));
        if (length.IsZero)
            throw new ArithmeticException("The stored offset basis has no regular normal at the requested parameters.");
        return OffsetSurface3d.Displace(point, cross.Scale(ScaledNumber.From(1).Divide(length)), ScaledNumber.From(distance));
    }

    /// <inheritdoc/>
    /// <exception cref="ArithmeticException">The basis does not have finite regular derivatives at the evaluated parameters.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
    {
        var (basis, uv, domain, distance) = SelectBasis(new(u, v));
        if (distance == 0)
            return LegacySurfaceEvaluation.EvaluateFirst(basis, uv, domain, SplineKnotSide.Right);
        // SolidCore names its default span "from left" because it starts at the knot.
        return OffsetSurface3d.EvaluateOffset(LegacySurfaceEvaluation.EvaluateJet(basis, uv, domain, SplineKnotSide.Right), distance);
    }

    private (ISurface3d Basis, Point2d Uv, Bounds2d Domain, double Distance) SelectBasis(Point2d uv)
    {
        if (!uv.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(uv));
        var basis = Basis;
        var domain = _basisDomain;
        var distance = Distance;
        if (basis is LegacyOffsetSurface inner)
        {
            // The native evaluator adds one nested distance on the original surface.
            // Only the outer record's extension participates in selection.
            basis = inner.Basis;
            domain = inner._basisDomain;
            if (basis is LegacyOffsetSurface)
                throw new NotSupportedException("Legacy offset evaluation supports at most two nested distances.");
            distance += inner.Distance;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The sum of the stored offset distances is outside the finite range.");
        }

        if (domain.Contains(uv))
            return (basis, uv, domain, distance);
        var selected = ExtendedBasis ?? basis;
        var selectedDomain = ExtendedBasis is null ? domain : _extendedDomain;
        if (selectedDomain.Contains(uv))
            return (selected, uv, selectedDomain, distance);
        if (!AllowsExtension)
            return (selected, LegacySurfaceEvaluation.Clamp(selectedDomain, uv), selectedDomain, distance);

        var seed = LegacySurfaceEvaluation.ReadRuledBasis(selected) ??
            throw new NotSupportedException("The selected archived surface has no spline for ruled extension.");
        var singularities = LegacySurfaceEvaluation.ReadRuledBasis(basis) is BSplineSurface original
            ? original.FindSingularities() : (SurfaceBoundarySides?)null;
        var extension = OffsetBasisExtension.Create(seed, singularities) with
        {
            SourceDomain = selectedDomain,
            PeriodicU = PeriodicU,
            PeriodicV = PeriodicV,
        };
        var mapped = extension.Map(uv);
        if (selectedDomain.Contains(mapped))
            return (selected, mapped, selectedDomain, distance);
        // Keep queries immutable. An extension made here is local to this evaluation.
        var expanded = extension.Prepare(new Bounds2d(mapped), OffsetBasisExtensionMode.FromCurrent);
        return (expanded.Extended ?? selected, mapped, expanded.ActiveDomain, distance);
    }
}
