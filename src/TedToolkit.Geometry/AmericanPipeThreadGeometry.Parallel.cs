// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the parallel pipe class rules in solidcore/src/threads/pipe/american.rs.

namespace TedToolkit.Geometry;

/// <summary>The H28 classes and side-specific tolerances of American pipe threads.</summary>
public enum AmericanPipeThreadClass
{
    /// <summary>The NPSM external class 2A.</summary>
    A2,
    /// <summary>The NPSM internal class 2B.</summary>
    B2,
    /// <summary>An external class or external gauge condition.</summary>
    External,
    /// <summary>An internal class or internal gauge condition.</summary>
    Internal,
}

/// <summary>An NPSF pitch diameter cell kept as printed in H28, in inches.</summary>
/// <param name="Printed">The published maximum pitch diameter.</param>
/// <param name="Predicted">The maximum calculated by the underlying rule.</param>
/// <param name="SetsMinimum">Whether the published value also forms the basis of the lower limit.</param>
public readonly record struct AmericanPipePitchCorrection(double Printed, double Predicted, bool SetsMinimum);

/// <summary>H28 limits of size for an American parallel pipe thread, in inches.</summary>
/// <param name="Class">The handbook class.</param>
/// <param name="Side">The side of the thread pair.</param>
/// <param name="Diameters">The limits provided by the handbook or the rule.</param>
/// <param name="Allowance">The diameter clearance at the external pitch diameter, when defined.</param>
/// <param name="PitchCorrection">The published pitch diameter exception, when retained.</param>
public readonly record struct AmericanPipeThreadClassLimits(AmericanPipeThreadClass Class, ThreadSide Side, ThreadSizeLimits Diameters,
    double? Allowance = null, AmericanPipePitchCorrection? PitchCorrection = null);

public static partial class AmericanPipeThreadGeometry
{
    private static readonly Dictionary<uint, (int External, int Internal, int MinorMaximum)> NpsmInputs = new()
    {
        [2] = (36, 47, 364), [4] = (44, 58, 481), [6] = (45, 59, 612), [8] = (51, 67, 759), [12] = (53, 69, 970), [16] = (58, 76, 1211),
        [20] = (60, 78, 1555), [24] = (61, 79, 1794), [32] = (62, 81, 2268), [40] = (74, 98, 2727), [48] = (76, 99, 3353),
        [56] = (77, 100, 3848), [64] = (77, 100, 4346), [80] = (79, 105, 5408), [96] = (81, 105, 6464),
    };

    /// <summary>Gets the class label used in the handbook catalogue.</summary>
    public static string GetClassName(AmericanPipeThreadClass toleranceClass) => toleranceClass switch
    {
        AmericanPipeThreadClass.A2 => "2A", AmericanPipeThreadClass.B2 => "2B",
        AmericanPipeThreadClass.External => "external", AmericanPipeThreadClass.Internal => "internal",
        _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The American pipe class is unrecognized."),
    };

    /// <summary>Parses a handbook class label, matching case exactly.</summary>
    public static bool TryParseClass(string? name, out AmericanPipeThreadClass toleranceClass)
    {
        var parsed = name switch
        {
            "2A" => AmericanPipeThreadClass.A2, "2B" => AmericanPipeThreadClass.B2,
            "external" => AmericanPipeThreadClass.External, "internal" => AmericanPipeThreadClass.Internal,
            _ => (AmericanPipeThreadClass?)null,
        };
        toleranceClass = parsed.GetValueOrDefault();
        return parsed.HasValue;
    }

    /// <summary>Predicts the internal NPSC, NPSF or NPSI limits for any NPT nominal size without publishing a new catalogue entry.</summary>
    public static AmericanPipeThreadClassLimits PredictInternalClassLimits(AmericanPipeThreadSeries series, PipeNominalSize size)
    {
        if (series is not (AmericanPipeThreadSeries.Npsc or AmericanPipeThreadSeries.Npsf or AmericanPipeThreadSeries.Npsi))
            throw new KeyNotFoundException("The requested series has no extrapolated internal tolerance rule.");
        return GetStraightLimits(series, size, AmericanPipeThreadClass.Internal, keepPrinted: false);
    }

    internal static AmericanPipeThreadClassLimits GetClassLimits(AmericanPipeThreadSize thread, AmericanPipeThreadClass toleranceClass)
    {
        if (!thread.AvailableClasses.Contains(toleranceClass))
            throw new KeyNotFoundException("This American pipe thread does not offer the class.");
        if (thread.IsTapered)
            throw new ArgumentException("The tapered pipe thread takes a gauge tolerance.", nameof(toleranceClass));
        return GetStraightLimits(thread.Series, thread.NominalSize, toleranceClass, keepPrinted: true);
    }

    private static AmericanPipeThreadClassLimits GetStraightLimits(AmericanPipeThreadSeries series, PipeNominalSize size,
        AmericanPipeThreadClass toleranceClass, bool keepPrinted)
    {
        var b = GetListedDimensions(size);
        var pitch = new ThreadFraction(1, 1) / b.ThreadsPerInch;
        var oneTurn = NominalTaper * pitch;
        var tolerance = new ThreadFraction(3, 2) * oneTurn;
        var result = series switch
        {
            AmericanPipeThreadSeries.Npsc => PitchOnly(toleranceClass, (b.E1 - tolerance).Round(4), (b.E1 + tolerance).Round(4)),
            AmericanPipeThreadSeries.Npsf => GetNpsfLimits(size.Sixteenths, b.E1, oneTurn, tolerance, keepPrinted),
            AmericanPipeThreadSeries.Npsi => GetNpsiLimits(b.E1, oneTurn, tolerance),
            AmericanPipeThreadSeries.Npsl => GetNpslLimits(toleranceClass, size.Sixteenths, b, pitch, oneTurn),
            AmericanPipeThreadSeries.Npsm => GetNpsmLimits(toleranceClass, size.Sixteenths, b, pitch),
            _ => throw new KeyNotFoundException("This pipe series has no parallel tolerance rule."),
        };
        if (result.Diameters.GetIssue() != ThreadSizeLimitIssue.None)
            throw new ArgumentException("The American parallel thread produces invalid or unordered diameter limits.");
        return result;
    }

    private static AmericanPipeThreadClassLimits GetNpsfLimits(uint size, ThreadFraction e1, ThreadFraction turn,
        ThreadFraction tolerance, bool keepPrinted)
    {
        var predicted = (e1 - new ThreadFraction(3, 8) * turn).Round(4);
        var printedUnits = keepPrinted ? size switch { 4 => 4904, 8 => 7767, 16 => 12365, _ => 0 } : 0;
        if (printedUnits == 0)
            return PitchOnly(AmericanPipeThreadClass.Internal, (predicted - tolerance).Round(4), predicted);
        var printed = new ThreadFraction(printedUnits, 10000);
        var setsMinimum = size is 4 or 8;
        var lower = ((setsMinimum ? printed : predicted) - tolerance).Round(4);
        var result = PitchOnly(AmericanPipeThreadClass.Internal, lower, printed);
        return result with { PitchCorrection = new(printed.ToCheckedDouble(), predicted.ToCheckedDouble(), setsMinimum) };
    }

    private static AmericanPipeThreadClassLimits GetNpsiLimits(ThreadFraction e1, ThreadFraction turn, ThreadFraction tolerance)
    {
        var maximum = (e1 + new ThreadFraction(5, 8) * turn).Round(4);
        return PitchOnly(AmericanPipeThreadClass.Internal, (maximum - tolerance).Round(4), maximum);
    }

    private static AmericanPipeThreadClassLimits GetNpslLimits(AmericanPipeThreadClass toleranceClass, uint size,
        AmericanPipeExactDimensions b, ThreadFraction pitch, ThreadFraction turn)
    {
        var e1 = size switch
        {
            2 => b.E0 + new ThreadFraction(1800, 10000) * NominalTaper,
            4 => b.E0 + new ThreadFraction(2000, 10000) * NominalTaper,
            _ => b.E1,
        };
        var tolerance = new ThreadFraction(3, 2) * turn.Round(5);
        var externalMaximum = (e1 + new ThreadFraction(4, 1) * turn).Round(4);
        var internalMinimum = (e1 + new ThreadFraction(5, 1) * turn).Round(4, tiesAwayFromZero: true);
        var depth = new ThreadFraction(666025, 1000000) * pitch;
        if (toleranceClass == AmericanPipeThreadClass.External)
        {
            var limits = new ThreadSizeLimits(new(Maximum: Round(externalMaximum + depth, 3)),
                Diameter((externalMaximum - tolerance).Round(4), externalMaximum), default);
            return new(toleranceClass, ThreadSide.External, limits, (internalMinimum - externalMaximum).ToCheckedDouble());
        }
        return new(toleranceClass, ThreadSide.Internal, new(default, Diameter(internalMinimum, (internalMinimum + tolerance).Round(4)),
            new(Minimum: Round(internalMinimum - depth, 3))));
    }

    private static AmericanPipeThreadClassLimits GetNpsmLimits(AmericanPipeThreadClass toleranceClass, uint size,
        AmericanPipeExactDimensions b, ThreadFraction pitch)
    {
        var input = NpsmInputs[size];
        var internalMinimum = b.E1.Round(4);
        if (toleranceClass == AmericanPipeThreadClass.B2)
        {
            var pitchDiameter = Diameter(internalMinimum, internalMinimum + new ThreadFraction(input.Internal, 10000));
            var minor = new ThreadDiameterLimits(Round(internalMinimum - new ThreadFraction(433005, 1000000) * pitch, 3), input.MinorMaximum / 1000.0);
            return new(toleranceClass, ThreadSide.Internal, new(default, pitchDiameter, minor));
        }
        var externalTolerance = new ThreadFraction(input.External, 10000);
        var allowance = (new ThreadFraction(3, 10) * externalTolerance).Round(4);
        var externalMaximum = internalMinimum - allowance;
        var majorMaximum = (externalMaximum + new ThreadFraction(649525, 1000000) * pitch).Round(3);
        var majorTolerance = .06 * Math.Pow(pitch.ToCheckedDouble(), 2.0 / 3);
        var roundedMajorTolerance = (int)(ThreadNumberRounding.RoundDecimalToEven(majorTolerance, 12, 3) * 1000);
        var major = Diameter(majorMaximum - new ThreadFraction(roundedMajorTolerance, 1000), majorMaximum);
        return new(toleranceClass, ThreadSide.External, new(major, Diameter(externalMaximum - externalTolerance, externalMaximum), default), allowance.ToCheckedDouble());
    }

    private static AmericanPipeThreadClassLimits PitchOnly(AmericanPipeThreadClass toleranceClass, ThreadFraction minimum, ThreadFraction maximum) =>
        new(toleranceClass, ThreadSide.Internal, new(default, Diameter(minimum, maximum), default));

    private static ThreadDiameterLimits Diameter(ThreadFraction minimum, ThreadFraction maximum) => new(minimum.ToCheckedDouble(), maximum.ToCheckedDouble());
}
