// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the natural and ruled spline constructions and distance solve in surface/extend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Specifies the analytic continuation of a spline boundary in a certified distance solve.</summary>
public enum CertifiedSurfaceContinuation
{
    /// <summary>Continues the endpoint polynomial in homogeneous coordinates.</summary>
    Natural,

    /// <summary>Continues the boundary in its tangent direction using homogeneous straight generators.</summary>
    Ruled,

    /// <summary>Reflects the preceding piece while matching first derivatives at the joint.</summary>
    Tangent,

    /// <summary>Reflects the preceding span while matching first derivatives and, for degree two or higher,
    /// second derivatives at the joint.</summary>
    Curvature,
}

/// <summary>Describes how the certified boundary extension ended.</summary>
public enum CertifiedSurfaceExtensionStatus
{
    /// <summary>No candidate met the distance and numerical enclosures.</summary>
    DistanceNotCertified,

    /// <summary>The requested distance was certified.</summary>
    Extended,

    /// <summary>The shortest usable knot step is proved to exceed the requested distance.</summary>
    BelowParameterResolution,

    /// <summary>The continuation encountered a weight that could not be proved positive.</summary>
    NonpositiveWeight,

    /// <summary>The angular domain would exceed one turn.</summary>
    OverOneTurn,

    /// <summary>The requested spherical latitude would cross a pole.</summary>
    PastPole,

    /// <summary>The conical height could not be kept on the original side of the apex.</summary>
    PastApex,

    /// <summary>The midpoint is on the rotation axis and has no sweep length.</summary>
    DegenerateSide,

    /// <summary>The support has no certified continuation for the requested mode and chart.</summary>
    UnsupportedSurface,

    /// <summary>The continuing strip crosses the original sheet away from their shared boundary.</summary>
    CrossesSource,
}

/// <summary>A spline boundary extension and its geometric evidence.</summary>
/// <param name="Status">The extension outcome.</param>
/// <param name="Surface">The extended spline, or the original for an unresolved knot step.</param>
/// <param name="Length">The length enclosure over the added region, when an extension was accepted.</param>
/// <param name="MaximumConstructionError">The certified distance from the appended net to the exact continuation.</param>
/// <param name="WorkableDistance">A shorter certified distance found before a refusal, when available.</param>
public readonly record struct CertifiedSurfaceExtension(CertifiedSurfaceExtensionStatus Status, BSplineSurface? Surface = null,
    SurfaceSideLength? Length = null, double? MaximumConstructionError = null, double? WorkableDistance = null)
{
    /// <summary>Gets the certified displacement over the source domain when its net was re-expressed.</summary>
    public double MaximumSourceError { get; init; }
}

public sealed partial class BSplineSurface
{
    private const double ExtensionLengthStop = 1e-9;
    private const double ExtensionRoundingLimit = 1e-6;
    private const double ExtensionKnotMinimum = 1.2e-8;

    /// <summary>Extends one clamped boundary by a certified curve length across its midpoint.</summary>
    /// <param name="distance">The finite positive length in model units.</param>
    /// <param name="side">The single active boundary to extend.</param>
    /// <param name="continuation">The geometry of the appended span.</param>
    /// <param name="measurementDomain">An optional rectangle whose midpoint along the named side supplies the length
    /// measurement. Its named side must coincide with the active surface boundary.</param>
    /// <returns>The extension outcome and, on success, its length enclosure and construction error.</returns>
    /// <remarks>The source parameterization is retained. A ruled extension beyond the reach of unequal end weight ratios
    /// re-expresses the source in a higher transverse degree and reports the displacement bound. The boundary knots become
    /// an interior joint of degree multiplicity. Use <see cref="IsExtensionDistanceUniform"/> before interpreting the
    /// midpoint certificate as a distance all along the side. A varying loft can reach the requested distance
    /// at the midpoint while its rows closer to the corners travel different lengths.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance, side, continuation, or measurement rectangle is invalid.</exception>
    /// <exception cref="ArgumentException">The named boundary is unclamped or would require changing original knots.</exception>
    public CertifiedSurfaceExtension ExtendBoundaryByCertifiedDistance(double distance, SurfaceBoundarySides side,
        CertifiedSurfaceContinuation continuation = CertifiedSurfaceContinuation.Natural, Bounds2d? measurementDomain = null)
    {
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (continuation is < CertifiedSurfaceContinuation.Natural or > CertifiedSurfaceContinuation.Curvature)
            throw new ArgumentOutOfRangeException(nameof(continuation));
        var active = ActiveSurfaceBounds;
        var domain = ValidateActiveDomain(measurementDomain, nameof(measurementDomain));
        var (alongU, boundary) = ReadMeasureSide(side, active);
        if (ReadMeasureSide(side, domain).Parameter != boundary)
            throw new ArgumentOutOfRangeException(nameof(measurementDomain), "The measured side must be at the active boundary.");
        var atStart = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var degree = alongU ? DegreeU : DegreeV;
        var knots = alongU ? _knotsU : _knotsV;
        var otherEnd = atStart ? knots[^1] : knots[0];
        var firstInside = atStart ? knots[degree + 1] : knots[^(degree + 2)];
        var span = Math.Abs(firstInside - boundary);
        if (!(span > 0 && double.IsFinite(span)) || boundary != (atStart ? knots[0] : knots[^1]) ||
            !KeepsDistinctKnots(knots, RequiredKnotGap(knots[0], knots[^1])))
            throw new ArgumentException("The continuation requires a clamped, resolvable boundary knot vector.", nameof(side));
        var sign = atStart ? -1 : 1;
        var least = FindMinimumKnotStep(boundary, otherEnd, span, sign);
        var endpoint = domain.Midpoint;
        var (_, du, dv) = EvaluateWithDerivatives(alongU ? boundary : endpoint.X, alongU ? endpoint.Y : boundary);
        var speed = (alongU ? du : dv).Length;
        var result = Solve(step =>
        {
            if (!TryReadTarget(step, out var target))
                return default;
            var (surface, error, weightLimited) = BuildCertifiedContinuation(alongU, atStart, target, boundary, firstInside, continuation);
            return (surface, error, weightLimited, 0);
        });
        if (result.Status != CertifiedSurfaceExtensionStatus.DistanceNotCertified || continuation != CertifiedSurfaceContinuation.Ruled ||
            PrepareRuledProduct(alongU, atStart, boundary, firstInside) is not { } product)
            return result;

        var regraded = Solve(step => TryReadTarget(step, out var target) ? product.Build(target) : default);
        if (regraded.Status != CertifiedSurfaceExtensionStatus.DistanceNotCertified)
            return regraded;
        return (regraded.WorkableDistance ?? 0) > (result.WorkableDistance ?? 0) ? regraded : result;

        bool TryReadTarget(double step, out double target)
        {
            target = boundary + sign * step;
            return double.IsFinite(target) && Math.Abs(target - boundary) >= RequiredKnotGap(otherEnd, target);
        }

        CertifiedSurfaceExtension Solve(Func<double, (BSplineSurface? Surface, double Error, bool WeightLimited,
            double SourceError)> build) => SolveCertifiedExtension(distance, side, domain, least, speed, span, build);
    }

    private CertifiedSurfaceExtension SolveCertifiedExtension(double distance, SurfaceBoundarySides side, Bounds2d domain,
        double least, double speed, double span, Func<double, (BSplineSurface? Surface, double Error, bool WeightLimited,
            double SourceError)> build)
    {
        var lo = 0d;
        var hi = double.PositiveInfinity;
        var loResidual = -distance;
        var hiResidual = double.NaN;
        var lastSide = 0;
        double? workable = null;
        var weightLimited = false;

        var shortest = TryMeasure(least);
        if (shortest.Candidate is { } minimum)
        {
            if (Accepts(minimum, distance))
                return Result(minimum);
            if (minimum.Length.Converged && minimum.Length.Lower > distance)
                return new(CertifiedSurfaceExtensionStatus.BelowParameterResolution, this);
            RecordWorkable(minimum);
            if (minimum.Length.Upper < distance)
                (lo, loResidual) = (least, LengthResidual(minimum.Length));
        }
        var suggested = distance / speed;
        var ask = Math.Max(least, suggested > 0 && double.IsFinite(suggested) ? suggested : span);
        for (var iteration = 0; iteration < 60; iteration++)
        {
            var trial = ask == least ? shortest : TryMeasure(ask);
            if (trial.Candidate is { } candidate)
            {
                if (Accepts(candidate, distance))
                    return Result(candidate);
                RecordWorkable(candidate);
                if (candidate.Length.Upper < distance && ask >= lo)
                {
                    (lo, loResidual) = (ask, LengthResidual(candidate.Length));
                    ask *= 2;
                    if (double.IsFinite(ask))
                        continue;
                }
                else
                {
                    hiResidual = candidate.Length.Lower > distance ? LengthResidual(candidate.Length) : double.NaN;
                }
            }
            weightLimited |= trial.WeightLimited;
            hi = ask;
            break;
        }

        if (double.IsFinite(hi))
            for (var iteration = 0; iteration < 200; iteration++)
            {
                var fraction = double.IsFinite(hiResidual) ? -loResidual / (hiResidual - loResidual) : .5;
                var step = Math.Max(least, double.Lerp(lo, hi, fraction));
                if (!(lo < step && step < hi))
                    step = Math.Max(least, double.Lerp(lo, hi, .5));
                if (!(lo < step && step < hi))
                    break;
                var trial = step == least ? shortest : TryMeasure(step);
                if (trial.Candidate is { } candidate)
                {
                    if (Accepts(candidate, distance))
                        return Result(candidate);
                    RecordWorkable(candidate);
                    if (candidate.Length.Upper < distance)
                    {
                        (lo, loResidual) = (step, LengthResidual(candidate.Length));
                        if (lastSide == -1)
                            hiResidual *= .5;
                        lastSide = -1;
                        continue;
                    }
                    hiResidual = candidate.Length.Lower > distance ? LengthResidual(candidate.Length) : double.NaN;
                    if (double.IsFinite(hiResidual))
                        weightLimited = false;
                    if (lastSide == 1 && double.IsFinite(hiResidual))
                        loResidual *= .5;
                }
                else
                    hiResidual = double.NaN;
                hi = step;
                weightLimited |= trial.WeightLimited;
                lastSide = 1;
            }
        return new(weightLimited ? CertifiedSurfaceExtensionStatus.NonpositiveWeight
            : CertifiedSurfaceExtensionStatus.DistanceNotCertified, WorkableDistance: workable);

        (ExtensionCandidate? Candidate, bool WeightLimited) TryMeasure(double step)
        {
            try
            {
                var (surface, error, weightLimited, sourceError) = build(step);
                if (surface is null)
                    return (null, weightLimited);
                var length = surface.GetLengthAcrossSide(side, domain, ExtensionLengthStop * .5);
                return (new(surface, length, error, sourceError), false);
            }
            catch (ArithmeticException)
            {
                return default;
            }
        }

        void RecordWorkable(ExtensionCandidate candidate)
        {
            var proven = candidate.Length.Lower;
            if (proven > (workable ?? 0) && Accepts(candidate, proven))
                workable = proven;
        }

        double LengthResidual(SurfaceSideLength length) => double.Lerp(length.Lower, length.Upper, .5) - distance;

        static CertifiedSurfaceExtension Result(ExtensionCandidate candidate) =>
            new(CertifiedSurfaceExtensionStatus.Extended, candidate.Surface, candidate.Length, candidate.Error)
            {
                MaximumSourceError = candidate.SourceError,
            };
    }

    private readonly record struct ExtensionCandidate(BSplineSurface Surface, SurfaceSideLength Length, double Error, double SourceError);

    private static bool Accepts(ExtensionCandidate candidate, double distance)
    {
        var length = candidate.Length;
        var stop = ExtensionLengthStop * distance;
        var rounding = ExtensionRoundingLimit * distance;
        var allowance = Math.Max(stop, length.Truncation + length.Rounding);
        return length.Converged && length.Truncation <= stop && length.Rounding <= rounding && candidate.Error <= rounding &&
            length.Lower >= distance - allowance && length.Upper <= distance + allowance;
    }

    private static double FindMinimumKnotStep(double boundary, double otherEnd, double span, int sign)
    {
        var epsilon = double.BitIncrement(1d) - 1;
        var step = Math.Max(ExtensionKnotMinimum, span * epsilon);
        for (var iteration = 0; iteration < 8; iteration++)
        {
            var target = boundary + sign * step;
            var gap = Math.Abs(target - boundary);
            var required = RequiredKnotGap(otherEnd, target);
            if (gap >= required && 1 + step / span > 1)
                return step;
            step += Math.Max(required - gap, Math.Max(Math.Abs(target) * epsilon, step * epsilon));
        }
        throw new ArgumentException("The boundary cannot carry a representable extension knot.");
    }

    private static double RequiredKnotGap(double first, double last) =>
        Math.Max(ExtensionKnotMinimum, Line3d.EffectiveZero * (1 + Math.Max(Math.Abs(first), Math.Abs(last))));

    private static bool KeepsDistinctKnots(ReadOnlySpan<double> knots, double gap)
    {
        for (var i = 1; i < knots.Length; i++)
            if (knots[i] != knots[i - 1] && knots[i] - knots[i - 1] < gap)
                return false;
        return true;
    }
}
