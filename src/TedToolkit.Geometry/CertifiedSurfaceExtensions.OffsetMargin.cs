// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach.rs::{extended_by_margin,shortest_across}.

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    /// <summary>Extends a surface for an offset intersection and tries to compensate for narrowing along its sides.</summary>
    /// <param name="surface">The support, optionally wrapped by an offset.</param>
    /// <param name="domain">The source rectangle in the support chart.</param>
    /// <param name="margin">The finite nonnegative distance requested past the sides in model units.</param>
    /// <param name="cancellationToken">Cancels the side solves and width checks.</param>
    /// <returns>The extension and its per-side evidence, or the original support for a zero margin or a refusal.</returns>
    /// <remarks>Starts with a ruled extension measured at the side midpoints. For spline strips with matching row bases and
    /// weights, it uses a lower width bound to try one longer extension. Where the longer request is refused, the first result stands.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or domain is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static CertifiedSurfaceSidesExtension ExtendForOffset(this ISurface3d surface, Bounds2d domain, double margin,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(margin >= 0 && double.IsFinite(margin)))
            throw new ArgumentOutOfRangeException(nameof(margin));
        if (!(domain.Width > 0 && domain.Height > 0))
            throw new ArgumentOutOfRangeException(nameof(domain));
        cancellationToken.ThrowIfCancellationRequested();
        if (margin == 0)
            return new(surface, domain, domain, []);

        var first = Extend(margin);
        if (first.Failure is not null || GetShortestOffsetExtension(surface, first, cancellationToken) is not { } shortest ||
            shortest >= margin * (1 - 1e-9))
            return first;
        var asked = margin * (margin / shortest);
        if (!double.IsFinite(asked))
            return first;
        var longer = Extend(asked);
        return longer.Failure is null ? longer : first;

        CertifiedSurfaceSidesExtension Extend(double distance) => surface.ExtendBoundariesByCertifiedDistance(domain, distance,
            continuation: CertifiedSurfaceContinuation.Ruled, cancellationToken: cancellationToken);
    }

    internal static double? GetShortestOffsetExtension(ISurface3d source, CertifiedSurfaceSidesExtension extension,
        CancellationToken cancellationToken = default)
    {
        var final = extension.Surface;
        while (source is OffsetSurface3d nearOffset && final is OffsetSurface3d farOffset)
        {
            source = nearOffset.Basis;
            final = farOffset.Basis;
        }
        if (source is not BSplineSurface || final is not BSplineSurface spline)
            return null;

        var original = extension.SourceDomain;
        var grown = extension.Domain;
        var shortest = double.PositiveInfinity;
        foreach (var side in extension.Sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (side.Status != CertifiedSideExtensionStatus.Extended)
                continue;
            var alongU = IsUSide(side.Side);
            var low = IsLowSide(side.Side);
            var from = alongU ? original.U : original.V;
            var to = alongU ? grown.U : grown.V;
            var stations = alongU ? original.V : original.U;
            var near = ReadRow(low ? from.Min : from.Max);
            var far = ReadRow(low ? to.Min : to.Max);
            if (near.Degree != far.Degree || !near.Knots.SequenceEqual(far.Knots) || !near.Weights.SequenceEqual(far.Weights))
                return null;
            var mean = default(Vector3d);
            for (var i = 0; i < near.ControlPoints.Length; i++)
                mean = mean.Add(far.ControlPoints[i].OffsetFrom(near.ControlPoints[i]));
            if (!mean.TryNormalizeDirection(out var direction))
                return null;

            // Equal positive weights express the station displacement as a convex combination.
            for (var i = 0; i < near.ControlPoints.Length; i++)
            {
                var delta = far.ControlPoints[i].OffsetFrom(near.ControlPoints[i]);
                var projection = delta.Dot(direction) - CertifiedGeometry.Gamma(16) * delta.Length;
                shortest = Math.Min(shortest, Math.BitDecrement(projection));
            }

            BSplineCurve ReadRow(double parameter) => (alongU ? spline.CreateIsoCurveAtU(parameter) :
                spline.CreateIsoCurveAtV(parameter)).Extract(stations);
        }
        return shortest > 0 && double.IsFinite(shortest) ? shortest : null;
    }
}
