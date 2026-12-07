// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the centred volume moments in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>The powers in the integrand X^x Y^y Z^z for a signed volume moment.</summary>
/// <param name="X">The power of the offset along the model X axis.</param>
/// <param name="Y">The power of the offset along the model Y axis.</param>
/// <param name="Z">The power of the offset along the model Z axis.</param>
public readonly record struct BrepMomentPowers(int X, int Y, int Z)
{
    internal bool IsVolume => (X | Y | Z) == 0;
    internal bool IsSupported => (uint)X <= 2 && (uint)Y <= 2 && (uint)Z <= 2 && X + Y + Z <= 2;

    internal Interval ReadPrimitive(RoundedVector3d point) =>
        Power(point.X, X).TightMultiply(Power(point.Y, Y)).TightMultiply(Power(point.Z, Z + 1)).TightDivide(Z + 1);

    private static Interval Power(Interval value, int exponent) => exponent switch
    {
        0 => 1,
        1 => value,
        2 => value.Square(),
        _ => value.Square().TightMultiply(value),
    };
}

/// <summary>An outward interval enclosing a signed volume moment.</summary>
/// <param name="Origin">The model-space origin used for the coordinate offsets.</param>
/// <param name="Powers">The powers of X, Y and Z in the integrand.</param>
/// <param name="Lower">The lower bound in model units raised to three plus the moment degree.</param>
/// <param name="Upper">The upper bound in the same units.</param>
/// <param name="GapAllowance">An upper bound on the magnitude of flux through the strips and caps that close the boundary.</param>
/// <param name="StopReason">Why refinement ended.</param>
/// <param name="FixedGapWidth">The outward width contributed by the fixed closures.</param>
/// <param name="GapWidthLowerBound">A lower bound on the achievable width within this certificate.</param>
/// <param name="Bisections">The number of face or strip cells subdivided.</param>
public readonly record struct BrepMomentEnclosure(Point3d Origin, BrepMomentPowers Powers, double Lower, double Upper,
    double GapAllowance, BrepVolumeEnclosureStop StopReason, double FixedGapWidth, double GapWidthLowerBound, int Bisections)
{
    /// <summary>Gets the interval width rounded upward.</summary>
    public double Width => ((Interval)Upper).TightSubtract(Lower).High;
}

public sealed partial class Brep
{
    /// <summary>Encloses a signed volume moment about the center of the body's model-space bounds.</summary>
    /// <param name="powers">The nonnegative axis powers with total degree at most two.</param>
    /// <param name="maximumWidth">The positive target interval width in the units of the moment.</param>
    /// <param name="enclosure">The bounds and the origin used in the integrand.</param>
    /// <param name="cancellationToken">Cancels the geometry scans and refinement.</param>
    /// <returns>True when a finite interval was certified, including when refinement stops before reaching its target.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The powers or target width are invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetVolumeMomentEnclosure(BrepMomentPowers powers, double maximumWidth, out BrepMomentEnclosure enclosure,
        CancellationToken cancellationToken = default)
    {
        ValidateMomentRequest(powers, maximumWidth);
        cancellationToken.ThrowIfCancellationRequested();
        enclosure = default;
        if (_faces.Length == 0 || !(IsClosedManifold || IsClosedTouchingSolids))
            return false;
        try
        {
            var bounds = GetBounds();
            return bounds.IsBounded && TryEncloseMoment(powers, bounds.Midpoint, maximumWidth, out enclosure, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Encloses a signed volume moment about a supplied model-space origin.</summary>
    /// <param name="powers">The nonnegative axis powers with total degree at most two.</param>
    /// <param name="origin">The reference point used to form the coordinate offsets.</param>
    /// <param name="maximumWidth">The positive target interval width in the units of the moment.</param>
    /// <param name="enclosure">The signed interval and its refinement outcome.</param>
    /// <param name="cancellationToken">Cancels the geometry scans and refinement.</param>
    /// <returns>True when a finite interval was certified, including when refinement stops before reaching its target.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The powers, origin, or target width are invalid.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public bool TryGetVolumeMomentEnclosure(BrepMomentPowers powers, Point3d origin, double maximumWidth,
        out BrepMomentEnclosure enclosure, CancellationToken cancellationToken = default)
    {
        ValidateMomentRequest(powers, maximumWidth);
        if (!origin.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(origin));
        return TryEncloseMoment(powers, origin, maximumWidth, out enclosure, cancellationToken);
    }

    private static void ValidateMomentRequest(BrepMomentPowers powers, double maximumWidth)
    {
        if (!powers.IsSupported)
            throw new ArgumentOutOfRangeException(nameof(powers));
        if (!(maximumWidth > 0))
            throw new ArgumentOutOfRangeException(nameof(maximumWidth));
    }

    private bool TryEncloseMoment(BrepMomentPowers powers, Point3d origin, double maximumWidth, out BrepMomentEnclosure enclosure,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        enclosure = default;
        if (powers.IsVolume)
        {
            if (!TryGetVolumeEnclosure(maximumWidth, out var volume, cancellationToken))
                return false;
            enclosure = new(origin, powers, volume.Enclosure.Lower, volume.Enclosure.Upper, volume.Enclosure.GapAllowance,
                volume.StopReason, volume.FixedGapWidth, volume.GapWidthLowerBound, volume.Bisections);
            return true;
        }
        if (_faces.Length == 0 || !IsManifoldSolid || !TryReadVolumeSenses(out var signs))
            return false;
        return TryEncloseProjectedMoment(powers, origin, maximumWidth, signs, out enclosure, cancellationToken);
    }

    private bool TryEncloseProjectedMoment(BrepMomentPowers powers, Point3d origin, double maximumWidth, int[] signs,
        out BrepMomentEnclosure enclosure, CancellationToken cancellationToken)
    {
        enclosure = default;
        var work = new VolumeFluxWork(2, maximumWidth, signOnly: false, refineStrips: true, powers);
        try
        {
            if (!TryEncloseProjectedBoundary(VolumeProjection.Cardinal(origin, 2), null, signs, 0,
                    out var bounds, out var refinement, cancellationToken, work) || refinement is not { } result)
                return false;
            enclosure = new(origin, powers, bounds.Lower, bounds.Upper, bounds.GapAllowance,
                result.Stop, result.FixedWidth, result.LeastWidth, result.Bisections);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
