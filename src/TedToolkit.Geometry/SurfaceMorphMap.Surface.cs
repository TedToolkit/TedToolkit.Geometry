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

        if (TryReuseTargetChart(source, domain, tolerance, out surface, out deviationBound))
            return true;

        var graphFit = PrepareNormalGraphFit(source.ControlPoints, source.Weights);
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
                if (!TryMapStation(us[i], vs[j], out samples[i * count + j]))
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
            if (!TryCertifySurfaceFit(source, candidate, us, vs, tolerance, graphFit, cancellationToken, out var proof))
                continue;
            surface = candidate;
            deviationBound = proof;
            return true;
        }
        return false;

        bool TryMapStation(double u, double v, out Point3d point) =>
            TryMapPoint(source.Evaluate(u, v), out point) ||
            graphFit is not null && SurfaceCertification.TryReadGapSurfaceJet(source, u, v, 0, out var jet, useDifferenceNets: true) &&
            TryReadGraphFitStation(graphFit, jet.Position, out point);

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

    // A source chart equal to the base plane has zero signed height everywhere. Full morphs in
    // either offset mode then have the target's exact spline representation in the matched chart.
    internal bool TryReuseTargetChart(BSplineSurface source, Bounds2d domain, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? target, out double deviationBound)
    {
        target = null;
        deviationBound = 0;
        if (_baseSurface is not PlanarSurface3d plane || _targetSurface is not BSplineSurface spline ||
            _directional is not null || _options is not { Scale: 1, SwapUV: false, FlipU: false, FlipV: false } ||
            source.DegreeU != 1 || source.DegreeV != 1 || !source.Weights.IsEmpty || source.ControlPoints.Length != 4 ||
            source.ActiveSurfaceBounds != domain || spline.ActiveSurfaceBounds != domain || _targetDomain != domain ||
            !spline.Weights.IsEmpty || spline.DegreeU > 3 || spline.DegreeV > 3 ||
            !IsCoordinateDirection(plane.AxisU) || !IsCoordinateDirection(plane.AxisV) || plane.AxisU.Dot(plane.AxisV) != 0 ||
            !HasClampedEnds(spline.KnotsU, spline.DegreeU) || !HasClampedEnds(spline.KnotsV, spline.DegreeV))
            return false;

        for (var i = 0; i < 4; i++)
        {
            var u = i < 2 ? _baseDomain.Min.X : _baseDomain.Max.X;
            var v = (i & 1) == 0 ? _baseDomain.Min.Y : _baseDomain.Max.Y;
            var point = source.ControlPoints[i];
            if (!MatchesCoordinate(point.X, plane.Origin.X, plane.AxisU.X, plane.AxisV.X, u, v) ||
                !MatchesCoordinate(point.Y, plane.Origin.Y, plane.AxisU.Y, plane.AxisV.Y, u, v) ||
                !MatchesCoordinate(point.Z, plane.Origin.Z, plane.AxisU.Z, plane.AxisV.Z, u, v))
                return false;
        }
        // Normal-to-normal still evaluates the target normal even when its height contribution is zero.
        if ((_options.OffsetMode == SurfaceMorphOffsetMode.NormalToNormal && !ProvesRegularSheetChart(spline)) ||
            !TryBoundTargetReuseRoundoff(source, spline, plane, domain, out var roundoff) || !(roundoff <= tolerance))
            return false;
        target = spline;
        deviationBound = roundoff;
        return true;

        static bool IsCoordinateDirection(Vector3d axis) =>
            Math.Abs(axis.X) == 1 && axis.Y == 0 && axis.Z == 0 ||
            Math.Abs(axis.Y) == 1 && axis.X == 0 && axis.Z == 0 ||
            Math.Abs(axis.Z) == 1 && axis.X == 0 && axis.Y == 0;

        static bool HasClampedEnds(ReadOnlySpan<double> knots, int degree) =>
            knots[0] == knots[degree] && knots[^1] == knots[knots.Length - 1 - degree];

        static bool MatchesCoordinate(double actual, double origin, double axisU, double axisV, double u, double v) =>
            ((Interval)origin).TightAdd(((Interval)axisU).TightMultiply(u)).TightAdd(((Interval)axisV).TightMultiply(v)) ==
            (Interval)actual;
    }

    private bool TryBoundTargetReuseRoundoff(BSplineSurface source, BSplineSurface target, PlanarSurface3d plane,
        Bounds2d domain, out double roundoff)
    {
        roundoff = 0;
        var u = new Interval(domain.Min.X, domain.Max.X);
        var v = new Interval(domain.Min.Y, domain.Max.Y);
        if (!SurfaceCertification.TryReadGapSurfaceJet(target, u, v, 1, out var jet, useDifferenceNets: true))
            return false;

        var scale = Math.Max(plane.Origin.MaximumMagnitude, Math.Max(ParameterMagnitude(_baseDomain.Min), ParameterMagnitude(_baseDomain.Max)));
        foreach (var point in source.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        foreach (var point in target.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);

        // Signed coordinate axes make projection a coordinate subtraction plus normalization.
        // The cubic evaluator uses only the local knot differences and at most 16 controls.
        // Conditioning by the smallest span covers cancellation in knot differences. The
        // derivative envelope carries the independently budgeted UV error into model space.
        var parameterScale = Math.Max(Math.Max(u.Magnitude, v.Magnitude), Math.Max(domain.Width, domain.Height));
        var span = Math.Min(SmallestSpan(target.KnotsU), SmallestSpan(target.KnotsV));
        if (!(double.IsNormal(scale) && scale <= double.MaxValue / 16 &&
            double.IsNormal(parameterScale) && parameterScale <= double.MaxValue / 16 && double.IsNormal(span)))
            return false;
        var unitError = (Interval)Math.BitIncrement(CertifiedGeometry.Gamma(4096));
        var coordinateError = unitError.TightMultiply(scale);
        var parameterError = unitError.TightMultiply(parameterScale);
        var shiftU = coordinateError.TightMultiply(domain.Width).TightDivide(_baseDomain.Width).TightAdd(parameterError);
        var shiftV = coordinateError.TightMultiply(domain.Height).TightDivide(_baseDomain.Height).TightAdd(parameterError);
        var evaluation = coordinateError.TightMultiply(((Interval)parameterScale).TightDivide(span).TightAdd(1));
        var displacement = shiftU.TightMultiply(jet.U.ScaledLength()).TightAdd(shiftV.TightMultiply(jet.V.ScaledLength()));
        var total = evaluation.TightMultiply(2).TightAdd(coordinateError).TightAdd(displacement);
        if (!total.IsFinite)
            return false;
        roundoff = total.High;
        return true;

        static double ParameterMagnitude(Point2d point) => Math.Max(Math.Abs(point.X), Math.Abs(point.Y));

        static double SmallestSpan(ReadOnlySpan<double> knots)
        {
            var width = double.PositiveInfinity;
            for (var i = 1; i < knots.Length; i++)
                if (knots[i] > knots[i - 1])
                    width = Math.Min(width, Math.BitDecrement(knots[i] - knots[i - 1]));
            return width;
        }
    }

    internal bool ProvesRegularSheetChart(BSplineSurface target)
    {
        var domain = target.ActiveSurfaceBounds;
        var u = new Interval(domain.Min.X, domain.Max.X);
        var v = new Interval(domain.Min.Y, domain.Max.Y);
        if (_baseSurface is not PlanarSurface3d plane || !TryReadProjectionGradients(plane, out var gradientU, out var gradientV) ||
            CrossesIrregularKnot(target.KnotsU, target.DegreeU, u) || CrossesIrregularKnot(target.KnotsV, target.DegreeV, v) ||
            !SurfaceCertification.TryReadGapSurfaceJet(target, u, v, 1, out var jet, useDifferenceNets: true))
            return false;

        // A projected chart whose normalized Jacobian stays less than one away from the
        // identity is injective on the rectangle, with positive orientation throughout.
        var uu = Scale(gradientU.Dot(jet.U), domain.Width, _baseDomain.Width).TightSubtract(1);
        var uv = Scale(gradientU.Dot(jet.V), domain.Height, _baseDomain.Width);
        var vu = Scale(gradientV.Dot(jet.U), domain.Width, _baseDomain.Height);
        var vv = Scale(gradientV.Dot(jet.V), domain.Height, _baseDomain.Height).TightSubtract(1);
        return (uu.Square() + uv.Square() + vu.Square() + vv.Square()).High < 1;

        static Interval Scale(Interval derivative, double sourceWidth, double projectedWidth) =>
            derivative.TightMultiply(sourceWidth).TightDivide(projectedWidth);
    }

    private bool TryCertifySurfaceFit(BSplineSurface source, BSplineSurface candidate, ReadOnlySpan<double> us,
        ReadOnlySpan<double> vs, double tolerance, NormalGraph.Fit? graphFit, CancellationToken cancellationToken, out double deviationBound)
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
            if (TryBoundSurfaceFitError(source, candidate, u, v, centerU, centerV, graphFit, out var bound, out var sampleGap))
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
        double centerU, double centerV, NormalGraph.Fit? graphFit, out double bound, out double sampleGap)
    {
        bound = double.PositiveInfinity;
        sampleGap = 0;
        if (!SurfaceCertification.TryReadGapSurfaceJet(source, centerU, centerV, 0, out var sourcePoint,
                useDifferenceNets: true) ||
            !SurfaceCertification.TryReadGapSurfaceJet(candidate, centerU, centerV, 0, out var candidatePoint,
                useDifferenceNets: true) ||
            !TryEncloseFitCenter(sourcePoint.Position, graphFit, out var mappedMiddle))
            return false;
        var centered = candidatePoint.Position - mappedMiddle;
        sampleGap = centered.ScaledLength().Low;
        if (!SurfaceCertification.TryReadGapSurfaceJet(source, u, v, 1, out var sourceJet, useDifferenceNets: true) ||
            !SurfaceCertification.TryReadGapSurfaceJet(candidate, u, v, 1, out var candidateJet, useDifferenceNets: true))
            return false;
        var enclosures = EncloseFitCell(sourceJet.Position, graphFit);
        if (enclosures.Jacobian is { } jacobian)
        {
            var changeU = (candidateJet.U - ApplyJacobian(jacobian, sourceJet.U)) * (u - centerU);
            var changeV = (candidateJet.V - ApplyJacobian(jacobian, sourceJet.V)) * (v - centerV);
            bound = (centered + changeU + changeV).ScaledLength().High;
        }
        if (enclosures.Position is { } mappedBounds)
            bound = Math.Min(bound, (candidateJet.Position - mappedBounds).ScaledLength().High);
        return double.IsFinite(bound);
    }
}
