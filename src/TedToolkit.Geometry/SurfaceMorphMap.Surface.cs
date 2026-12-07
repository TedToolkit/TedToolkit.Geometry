// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts refit_surface and certify_surface_fit in SolidCore's deform/brep.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceMorphMap
{
    /// <summary>Refits a bounded spline surface after mapping every point through this morph.</summary>
    /// <param name="source">The polynomial or positive-weight rational source surface.</param>
    /// <param name="domain">A finite positive-area rectangle within the active source chart.</param>
    /// <param name="tolerance">The finite positive model-space error limit.</param>
    /// <param name="surface">The refit on the original UV rectangle on success.</param>
    /// <param name="deviationBound">The outward upper bound on the paired-UV error on success.</param>
    /// <param name="cancellationToken">Cancels the fitting and proof search between evaluations.</param>
    /// <returns>True when the image is certified throughout the UV rectangle within the fitting budget.</returns>
    /// <remarks>The source rectangle must avoid positional jumps at its knots. The operation fits an untrimmed
    /// chart. An existing UV trim remains in the same coordinates and needs its own spatial lift verification.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRefitSurface(BSplineSurface source, Bounds2d domain, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? surface, out double deviationBound, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        source.ValidateActiveDomain(domain, nameof(domain));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        surface = null;
        deviationBound = 0;

        if (CrossesIrregularKnot(source.KnotsU, source.DegreeU, new(domain.Min.X, domain.Max.X), positionOnly: true) ||
            CrossesIrregularKnot(source.KnotsV, source.DegreeV, new(domain.Min.Y, domain.Max.Y), positionOnly: true))
            return false;
        if (_options.Scale == 0 && domain == source.ActiveSurfaceBounds)
        {
            surface = source;
            return true;
        }

        const int maximumSites = 65;
        Span<double> stationsU = stackalloc double[maximumSites];
        Span<double> stationsV = stackalloc double[maximumSites];
        var samples = new Point3d[maximumSites * maximumSites];
        for (var count = 5; count <= maximumSites; count = 2 * count - 1)
        {
            var us = stationsU[..count];
            var vs = stationsV[..count];
            if (!TryFillStations(domain.U, us) || !TryFillStations(domain.V, vs))
                return false;
            for (var i = 0; i < count; i++)
            for (var j = 0; j < count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryMapPoint(source.Evaluate(us[i], vs[j]), out samples[i * count + j]))
                    return false;
            }

            BSplineSurface candidate;
            try
            {
                candidate = BSplineSurface.InterpolateGrid(samples.AsSpan(0, count * count), us, vs, 3, 3);
            }
            catch (ArithmeticException)
            {
                return false;
            }
            if (!TryCertifySurfaceFit(source, candidate, us, vs, tolerance, cancellationToken, out var proof))
                continue;
            surface = candidate;
            deviationBound = proof;
            return true;
        }
        return false;

        static bool TryFillStations(ParameterInterval axis, Span<double> stations)
        {
            for (var i = 0; i < stations.Length; i++)
            {
                stations[i] = axis.Evaluate(i / (stations.Length - 1d));
                if (i > 0 && !(stations[i - 1] < stations[i]))
                    return false;
            }
            return true;
        }
    }

    private bool TryCertifySurfaceFit(BSplineSurface source, BSplineSurface candidate, ReadOnlySpan<double> us,
        ReadOnlySpan<double> vs, double tolerance, CancellationToken cancellationToken, out double deviationBound)
    {
        const int cellLimit = 65536;
        const int depthLimit = 10;
        deviationBound = 0;
        var pending = new Stack<(Interval U, Interval V, int Depth)>();
        for (var i = 1; i < us.Length; i++)
        for (var j = 1; j < vs.Length; j++)
            pending.Push((new(us[i - 1], us[i]), new(vs[j - 1], vs[j]), 0));
        var domainWidth = us[^1] - us[0];
        var domainHeight = vs[^1] - vs[0];
        var visited = 0;
        while (pending.TryPop(out var cell))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (++visited > cellLimit)
                return false;
            var (u, v, depth) = cell;
            var centerU = u.Low + (u.High - u.Low) / 2;
            var centerV = v.Low + (v.High - v.Low) / 2;
            if (TryBoundSurfaceFitError(source, candidate, u, v, centerU, centerV, out var bound, out var sampleGap))
            {
                if (sampleGap > tolerance)
                    return false;
                if (bound <= tolerance)
                {
                    deviationBound = Math.Max(deviationBound, bound);
                    continue;
                }
            }
            if (depth == depthLimit)
                return false;
            if ((u.High - u.Low) / domainWidth >= (v.High - v.Low) / domainHeight)
            {
                if (!(u.Low < centerU && centerU < u.High))
                    return false;
                pending.Push((new(centerU, u.High), v, depth + 1));
                pending.Push((new(u.Low, centerU), v, depth + 1));
            }
            else
            {
                if (!(v.Low < centerV && centerV < v.High))
                    return false;
                pending.Push((u, new(centerV, v.High), depth + 1));
                pending.Push((u, new(v.Low, centerV), depth + 1));
            }
        }
        return true;
    }

    private bool TryBoundSurfaceFitError(BSplineSurface source, BSplineSurface candidate, Interval u, Interval v,
        double centerU, double centerV, out double bound, out double sampleGap)
    {
        bound = double.PositiveInfinity;
        sampleGap = 0;
        if (!SurfaceCertification.TryReadGapSurfaceJet(source, centerU, centerV, 0, out var sourcePoint,
                useDifferenceNets: true) ||
            !SurfaceCertification.TryReadGapSurfaceJet(candidate, centerU, centerV, 0, out var candidatePoint,
                useDifferenceNets: true) ||
            !TryEncloseMappedBounds(ToBounds(sourcePoint.Position), out var mappedMiddle))
            return false;
        var centered = candidatePoint.Position - ReadBox(mappedMiddle);
        sampleGap = centered.ScaledLength().Low;
        if (!SurfaceCertification.TryReadGapSurfaceJet(source, u, v, 1, out var sourceJet, useDifferenceNets: true) ||
            !SurfaceCertification.TryReadGapSurfaceJet(candidate, u, v, 1, out var candidateJet, useDifferenceNets: true))
            return false;
        var sourceBounds = ToBounds(sourceJet.Position);
        if (TryEncloseJacobian(sourceBounds, out var jacobian))
        {
            var changeU = (candidateJet.U - ApplyJacobian(jacobian, sourceJet.U)) * (u - centerU);
            var changeV = (candidateJet.V - ApplyJacobian(jacobian, sourceJet.V)) * (v - centerV);
            bound = (centered + changeU + changeV).ScaledLength().High;
        }
        if (TryEncloseMappedBounds(sourceBounds, out var mappedBounds))
            bound = Math.Min(bound, (candidateJet.Position - ReadBox(mappedBounds)).ScaledLength().High);
        return double.IsFinite(bound);
    }
}
