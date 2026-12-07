// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts stretch_clears_on_surface in nurbs/b_spline_curve/p3.rs and sliver_within in trim_image.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static partial class TrimImageRadius
{
    private const int MaximumStretchPieces = 52;
    private const double SliverScale = 1024d / (1L << 52);

    internal static bool ClearsWithEndStretches(BSplineCurve trim, BSplineSurface surface, ParameterInterval domain,
        double tolerance, double startStretch, double endStretch, CancellationToken cancellationToken)
    {
        var start = domain.Min + startStretch;
        var end = domain.Max - endStretch;
        return start <= end && Clears(trim, surface, new(start, end), tolerance, cancellationToken) &&
            (startStretch == 0 || ClearsStretch(trim, surface, domain, SplineKnotSide.Right,
                startStretch, tolerance, cancellationToken)) &&
            (endStretch == 0 || ClearsStretch(trim, surface, domain, SplineKnotSide.Left,
                endStretch, tolerance, cancellationToken));
    }

    internal static bool ClearsStretch(BSplineCurve trim, BSplineSurface surface, ParameterInterval domain,
        SplineKnotSide side, double length, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(length > 0 && length <= domain.Length && double.IsFinite(length)) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) || domain.Min < trim.DomainStart || domain.Max > trim.DomainEnd ||
            trim.Weights.ContainsAnyExcept(1d))
            return false;

        var start = side == SplineKnotSide.Right;
        var parameter = start ? domain.Min : domain.Max;
        var span = SplineBasis.FindSpan(trim.Knots, trim.Degree, parameter, side);
        var knot = start ? Math.Min(trim.Knots[span + 1], domain.Max) : Math.Max(trim.Knots[span], domain.Min);
        var knotDistance = Math.Abs(knot - parameter);
        var magnitude = Math.Abs(parameter);
        var ulp = Math.BitIncrement(magnitude) - magnitude;
        var maximumUv = 0d;
        foreach (var p in trim.ControlPoints)
            maximumUv = Math.Max(maximumUv, double.Hypot(p.X, p.Y));

        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        trim.EvaluateDerivatives(parameter, derivatives, side);
        var speed = derivatives[0].Length;
        var acceleration = derivatives[1].Length;
        var allowedUv = SliverScale * maximumUv;
        var quarter = .25 * allowedUv;
        // Solve |C'| d + |C''| d² / 2 = L / 4 without subtracting nearly equal terms.
        var roundingDistance = 2 * quarter / (speed + Math.Sqrt(speed * speed + 2 * acceleration * quarter));
        var wanted = Math.Max(ulp, Math.Max(Math.ScaleB(length, -MaximumStretchPieces), roundingDistance));
        if (!(knotDistance > 0 && double.IsFinite(knotDistance) && wanted > 0 && double.IsFinite(wanted)))
            return false;
        var cut = Math.Min(wanted, knotDistance);
        var cutParameter = cut == knotDistance ? knot : AtDistance(cut);
        if (cutParameter == parameter || !SliverWithin(trim, surface, new(parameter, cutParameter), allowedUv))
            return false;

        for (var piece = 0; piece < MaximumStretchPieces; piece++)
        {
            var far = Math.ScaleB(length, -piece);
            if (far <= cut)
                break;
            var near = Math.Max(cut, far * .5);
            var nearParameter = near == cut ? cutParameter : AtDistance(near);
            // Compare the whole piece with half the growth line at its near endpoint.
            if (!Clears(trim, surface, new(nearParameter, AtDistance(far)), tolerance * (.5 * (near / length)), cancellationToken))
                return false;
            if (near == cut)
                break;
        }
        return true;

        double AtDistance(double distance) => start ? parameter + distance : parameter - distance;
    }

    private static bool SliverWithin(BSplineCurve trim, BSplineSurface surface, ParameterInterval domain, double allowedUv)
    {
        var (_, span, parameter) = ReadPieceParameter(trim, domain.Min, domain.Max);
        if (domain.Min < trim.Knots[span] || domain.Max > trim.Knots[span + 1])
            return false;
        var (u, v) = ComposeTrim(trim, span, parameter);
        var uvDiameter = (new RoundedVector3d(RadiusOfRange(u), RadiusOfRange(v), default).Length() * 2).High;
        if (!(uvDiameter <= allowedUv && double.IsFinite(uvDiameter)))
            return false;

        var (ur, vr) = ReadTrimRange(trim, span, u, v);
        Span<int> spansU = stackalloc int[MaximumPatches];
        Span<int> spansV = stackalloc int[MaximumPatches];
        var countU = FindSpans(surface.KnotsU, surface.DegreeU, ur, spansU);
        var countV = FindSpans(surface.KnotsV, surface.DegreeV, vr, spansV);
        if (countU == 0 || countV == 0 || countU * countV > MaximumPatches)
            return false;
        var jacobian = 0d;
        foreach (var spanU in spansU[..countU])
            foreach (var spanV in spansV[..countV])
            {
                if (!SurfaceCertification.TryReadJacobianUpperBound(surface, spanU, spanV, ur, vr, out var bound))
                    return false;
                jacobian = Math.Max(jacobian, bound);
            }
        var maxSurface = 0d;
        foreach (var point in surface.ControlPoints)
            maxSurface = Math.Max(maxSurface, point.MaximumMagnitude);

        var image = ((Interval)uvDiameter).TightMultiply(jacobian);
        var allowed = Math.Max(((Interval)SliverScale).TightMultiply(maxSurface).Low,
            ((Interval)allowedUv).TightMultiply(jacobian).Low);
        return image.IsFinite && image.High <= allowed;
    }
}
