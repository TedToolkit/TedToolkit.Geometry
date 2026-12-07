// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ISO 228-1 dimensions and ISO 7-1 gauge limits from solidcore/src/threads/pipe/iso.rs.

namespace TedToolkit.Geometry;

/// <summary>The class or side-specific gauge condition of an ISO pipe thread.</summary>
public enum IsoPipeThreadClass
{
    /// <summary>The ISO 228-1 external class A.</summary>
    A,
    /// <summary>The ISO 228-1 external class B.</summary>
    B,
    /// <summary>The ISO 7-1 external gauge condition for R.</summary>
    External,
    /// <summary>The internal G or Rp class, or the Rc internal gauge condition.</summary>
    Internal,
}

/// <summary>ISO pipe dimensions in millimetres, evaluated at the gauge plane for taper threads.</summary>
/// <param name="ThreadsPerInch">The exact whole threads-per-inch count.</param>
/// <param name="Pitch">The pitch as tabulated to 0.001 mm.</param>
/// <param name="ExactPitch">The axial pitch before rounding to table precision.</param>
/// <param name="Height">The radial thread height rounded to 0.001 mm.</param>
/// <param name="MajorDiameter">The basic major diameter.</param>
/// <param name="PitchDiameter">The basic pitch diameter.</param>
/// <param name="MinorDiameter">The basic minor diameter.</param>
public readonly record struct IsoPipeThreadBasicDimensions(int ThreadsPerInch, double Pitch, double ExactPitch, double Height,
    double MajorDiameter, double PitchDiameter, double MinorDiameter);

/// <summary>Parallel ISO pipe thread size limits in millimetres.</summary>
/// <param name="Class">The class for which the limits apply.</param>
/// <param name="Side">The side for which the limits apply.</param>
/// <param name="Diameters">The major, pitch and minor diameter limits supplied by the standard.</param>
/// <param name="DiametralTolerance">The Rp diametral tolerance on either side of the basic pitch and minor diameters.</param>
/// <param name="UsesPublishedPitchException">Whether the G limits retain the published 0.217 mm pitch diameter tolerance.</param>
public readonly record struct IsoPipeThreadClassLimits(IsoPipeThreadClass Class, ThreadSide Side, ThreadSizeLimits Diameters,
    double? DiametralTolerance = null, bool UsesPublishedPitchException = false);

/// <summary>A nonnegative number of ISO gauge turns in exact quarter turns.</summary>
/// <param name="Quarters">The number of quarter turns.</param>
public readonly record struct PipeGaugeTurns(byte Quarters)
{
    /// <summary>The number of full turns, with an exact fractional part.</summary>
    public double Turns => Quarters / 4.0;

    /// <summary>Formats an integer or fractional number of gauge turns.</summary>
    public override string ToString() => new PipeNominalSize((uint)Quarters * 4).Format();
}

/// <summary>External ISO gauge lengths in millimetres.</summary>
/// <param name="Nominal">The nominal gauge length from the small end.</param>
/// <param name="Minimum">The shortest gauge length.</param>
/// <param name="Maximum">The longest gauge length.</param>
public readonly record struct IsoPipeGaugeLength(double Nominal, double Minimum, double Maximum);

/// <summary>Minimum useful external thread lengths in millimetres at the limits of the gauge position.</summary>
/// <param name="AtNominalGauge">The minimum threaded length at the nominal gauge position.</param>
/// <param name="AtShortestGauge">The minimum threaded length at the shortest gauge position.</param>
/// <param name="AtLongestGauge">The minimum threaded length at the longest gauge position.</param>
public readonly record struct IsoPipeUsefulThreadLengths(double AtNominalGauge, double AtShortestGauge, double AtLongestGauge);

/// <summary>The ISO 7-1 gauge tolerance and optional side-specific lengths.</summary>
/// <param name="Side">The thread side.</param>
/// <param name="GaugeDiameters">The basic diameters at the gauge plane.</param>
/// <param name="Tolerance">The tolerance on the gauge position in exact quarter turns.</param>
/// <param name="ToleranceMillimetres">The informative conversion of the gauge tolerance, rounded to 0.1 mm.</param>
/// <param name="Length">The external gauge length and limits, when applicable.</param>
/// <param name="FittingAllowance">The extra fitting length of an external thread in quarter turns.</param>
/// <param name="FittingAllowanceMillimetres">The informative allowance, rounded to 0.1 mm.</param>
/// <param name="UsefulThreadLengths">The external useful thread lengths, when applicable.</param>
/// <param name="GaugePlaneBehindFace">The distance from the internal thread face to the gauge plane, when applicable.</param>
public readonly record struct IsoPipeThreadGauge(ThreadSide Side, IsoPipeThreadBasicDimensions GaugeDiameters, PipeGaugeTurns Tolerance,
    double ToleranceMillimetres, IsoPipeGaugeLength? Length = null, PipeGaugeTurns? FittingAllowance = null,
    double? FittingAllowanceMillimetres = null, IsoPipeUsefulThreadLengths? UsefulThreadLengths = null, double? GaugePlaneBehindFace = null);

/// <summary>Evaluates ISO pipe thread forms, fit limits and gauging dimensions.</summary>
public static class IsoPipeThreadGeometry
{
    /// <summary>The diameter change per unit axial length of an ISO 7-1 taper.</summary>
    public const double DiameterTaper = 1.0 / 16;

    private static readonly Dictionary<uint, int> MajorInchThousandths = new()
    {
        [2] = 383, [4] = 518, [6] = 656, [8] = 825, [10] = 902, [12] = 1041, [14] = 1189, [16] = 1309,
        [18] = 1492, [20] = 1650, [24] = 1882, [28] = 2116, [32] = 2347, [36] = 2587,
    };

    private static readonly Dictionary<uint, int> GaugeLengthTenths = new()
    {
        [1] = 40, [2] = 40, [4] = 60, [6] = 64, [8] = 82, [12] = 95, [16] = 104, [20] = 127,
        [24] = 127, [32] = 159, [40] = 175, [48] = 206, [64] = 254, [80] = 286, [96] = 286,
    };

    /// <summary>Gets the case-sensitive class label of a portable ISO pipe thread.</summary>
    public static string GetClassName(IsoPipeThreadClass toleranceClass) => toleranceClass switch
    {
        IsoPipeThreadClass.A => "A", IsoPipeThreadClass.B => "B", IsoPipeThreadClass.External => "external", IsoPipeThreadClass.Internal => "internal",
        _ => throw new ArgumentOutOfRangeException(nameof(toleranceClass), toleranceClass, "The ISO pipe class is unrecognized."),
    };

    /// <summary>Parses an ISO pipe class as it appears in the catalogue.</summary>
    public static bool TryParseClass(string? name, out IsoPipeThreadClass toleranceClass)
    {
        var parsed = name switch
        {
            "A" => IsoPipeThreadClass.A, "B" => IsoPipeThreadClass.B, "external" => IsoPipeThreadClass.External, "internal" => IsoPipeThreadClass.Internal,
            _ => (IsoPipeThreadClass?)null,
        };
        toleranceClass = parsed.GetValueOrDefault();
        return parsed.HasValue;
    }

    /// <summary>Gets the basic profile shared by G and ISO 7-1 where the size is present in both catalogues.</summary>
    public static IsoPipeThreadBasicDimensions GetBasicDimensions(PipeNominalSize size) => GetBasic(size).ToDimensions();

    /// <summary>Gets the internal ISO 7-1 T2/2 gauge tolerance for a listed size.</summary>
    public static PipeGaugeTurns GetInternalGaugeTolerance(PipeNominalSize size)
    {
        if (!IsoPipeThreadCatalogue.IsIso7Size(size.Sixteenths))
            throw new KeyNotFoundException("The nominal size is absent from ISO 7-1.");
        return new(GetInternalGaugeQuarters(size.Sixteenths));
    }

    internal static IsoPipeThreadClassLimits GetClassLimits(IsoPipeThreadSize size, IsoPipeThreadClass toleranceClass)
    {
        if (!size.AvailableClasses.Contains(toleranceClass))
            throw new KeyNotFoundException("The ISO pipe thread does not offer this class.");
        if (size.IsTapered)
            throw new ArgumentException("The tapered ISO pipe thread has a gauge tolerance.", nameof(toleranceClass));

        var basic = GetBasic(size.NominalSize);
        var nominal = size.NominalSize.Sixteenths;
        var side = GetSide(toleranceClass);
        if (size.Series == IsoPipeThreadSeries.Rp)
        {
            var tolerance = GetDiametralTolerance(nominal, basic.ThreadsPerInch);
            var pitch = new ThreadDiameterLimits(ToMillimetres(basic.PitchDiameter - tolerance), ToMillimetres(basic.PitchDiameter + tolerance));
            var minor = new ThreadDiameterLimits(ToMillimetres(basic.Minor - tolerance), ToMillimetres(basic.Minor + tolerance));
            return CheckLimits(new(toleranceClass, side, new(default, pitch, minor), ToMillimetres(tolerance)));
        }

        var publishedException = basic.ThreadsPerInch == 11 && nominal > 32;
        var pitchTolerance = basic.ThreadsPerInch switch
        {
            28 => 107, 19 => 125, _ when publishedException => 217, _ => GetDiametralTolerance(nominal, basic.ThreadsPerInch),
        };
        var minorTolerance = basic.ThreadsPerInch switch { 28 => 282, 19 => 445, 14 => 541, _ => 640 };
        var limits = side == ThreadSide.Internal
            ? new ThreadSizeLimits(new(Minimum: ToMillimetres(basic.Major)), new(ToMillimetres(basic.PitchDiameter), ToMillimetres(basic.PitchDiameter + pitchTolerance)),
                new(ToMillimetres(basic.Minor), ToMillimetres(basic.Minor + minorTolerance)))
            : new ThreadSizeLimits(new(ToMillimetres(basic.Major - 2 * pitchTolerance), ToMillimetres(basic.Major)),
                new(ToMillimetres(basic.PitchDiameter - (toleranceClass == IsoPipeThreadClass.A ? pitchTolerance : 2 * pitchTolerance)), ToMillimetres(basic.PitchDiameter)),
                new(Maximum: ToMillimetres(basic.Minor)));
        return CheckLimits(new(toleranceClass, side, limits, UsesPublishedPitchException: publishedException));
    }

    internal static IsoPipeThreadGauge GetGauge(IsoPipeThreadSize size)
    {
        if (!size.IsTapered)
            throw new ArgumentException("The parallel ISO pipe thread has limits of size.", nameof(size));
        var dimensions = size.GetBasicDimensions();
        var nominal = size.NominalSize.Sixteenths;
        if (size.Series == IsoPipeThreadSeries.Rc)
        {
            var quarters = GetInternalGaugeQuarters(nominal);
            return new(ThreadSide.Internal, dimensions, new(quarters), GetTenthsForTurns(quarters, dimensions.ThreadsPerInch) / 10.0,
                GaugePlaneBehindFace: dimensions.ExactPitch / 2);
        }
        var turns = nominal >= 40 ? (byte)6 : (byte)4;
        var tolerance = GetTenthsForTurns(turns, dimensions.ThreadsPerInch);
        var allowanceTurns = nominal switch { >= 80 => (byte)20, >= 64 => (byte)18, >= 40 => (byte)16, >= 32 => (byte)13, _ => (byte)11 };
        var allowance = GetTenthsForTurns(allowanceTurns, dimensions.ThreadsPerInch);
        var gauge = GaugeLengthTenths[nominal];
        var least = gauge - tolerance;
        var greatest = gauge + tolerance;
        return new(ThreadSide.External, dimensions, new(turns), tolerance / 10.0, new(gauge / 10.0, least / 10.0, greatest / 10.0),
            new(allowanceTurns), allowance / 10.0, new((gauge + allowance) / 10.0, (least + allowance) / 10.0, (greatest + allowance) / 10.0));
    }

    internal static ThreadGroove GetGroove(IsoPipeThreadSize size, ThreadSide side, IsoPipeThreadClass? toleranceClass)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        var dimensions = size.GetBasicDimensions();
        var (crest, root) = side == ThreadSide.External ? (dimensions.MajorDiameter, dimensions.MinorDiameter) : (dimensions.MinorDiameter, dimensions.MajorDiameter);
        var flank = double.DegreesToRadians(27.5);
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, dimensions.PitchDiameter, root,
            (dimensions.MajorDiameter - dimensions.MinorDiameter) / 2, dimensions.ExactPitch, out var groove))
            throw new ArgumentException("The basic ISO pipe form has no cuttable groove.");
        if (toleranceClass is { } selected)
        {
            var fit = GetClassLimits(size, selected);
            if (fit.Side != side)
                throw new ArgumentException("The ISO pipe tolerance is for the other thread side.", nameof(toleranceClass));
            if (!groove.TryPlaceParallel(fit.Diameters, dimensions.PitchDiameter, dimensions.MajorDiameter, dimensions.MinorDiameter, 1, out var modelled))
                throw new ArgumentException("The middle of the ISO pipe thread tolerance has no cuttable groove.", nameof(toleranceClass));
            return modelled;
        }
        if (!size.IsTapered)
            return groove;
        // Both cutter orientations use the external ISO 7-1 reference lengths at the shared gauge plane.
        var gauge = GetGauge(new(IsoPipeThreadSeries.R, size.NominalSize));
        return groove with { TaperOnDiameter = DiameterTaper, GaugeLength = gauge.Length!.Value.Nominal, ThreadLength = gauge.UsefulThreadLengths!.Value.AtNominalGauge };
    }

    internal static ThreadSide GetSide(IsoPipeThreadClass toleranceClass) => toleranceClass == IsoPipeThreadClass.Internal ? ThreadSide.Internal : ThreadSide.External;

    private static BasicMicrometres GetBasic(PipeNominalSize size)
    {
        if (!IsoPipeThreadCatalogue.TryFind(IsoPipeThreadSeries.G, size, out var listed))
            throw new KeyNotFoundException("The nominal size is absent from ISO pipe threads.");
        var tpi = listed.ThreadsPerInch;
        var nominal = size.Sixteenths;
        var major = nominal == 1 ? 7723 :
            MajorInchThousandths.TryGetValue(nominal, out var original) ? RoundToInteger(original * 25.4m) :
            RoundToInteger((nominal / 16m + (nominal <= 48 ? .460m : .450m)) * 25_400);
        var height = RoundToInteger(640_327m * 25_400 / (1_000_000m * tpi));
        return new(tpi, RoundToInteger(25_400m / tpi), height, major);
    }

    private static IsoPipeThreadClassLimits CheckLimits(IsoPipeThreadClassLimits result) => result.Diameters.GetIssue() == ThreadSizeLimitIssue.None
        ? result : throw new ArgumentException("The ISO pipe thread diameters are outside their valid order.");

    private static byte GetInternalGaugeQuarters(uint nominal) => nominal >= 40 ? (byte)6 : (byte)5;
    private static int GetDiametralTolerance(uint nominal, int tpi) => RoundToInteger(GetInternalGaugeQuarters(nominal) * 25_400m / (4 * 16 * tpi));
    private static int GetTenthsForTurns(byte quarters, int tpi) => RoundToInteger(quarters * 254m / (4 * tpi));
    private static int RoundToInteger(decimal value) => (int)decimal.Round(value, 0, MidpointRounding.AwayFromZero);
    private static double ToMillimetres(int micrometres) => micrometres / 1000.0;

    private readonly record struct BasicMicrometres(int ThreadsPerInch, int Pitch, int Height, int Major)
    {
        internal int PitchDiameter => Major - Height;
        internal int Minor => Major - 2 * Height;
        internal IsoPipeThreadBasicDimensions ToDimensions() => new(ThreadsPerInch, ToMillimetres(Pitch), 25.4 / ThreadsPerInch, ToMillimetres(Height),
            ToMillimetres(Major), ToMillimetres(PitchDiameter), ToMillimetres(Minor));
    }
}
