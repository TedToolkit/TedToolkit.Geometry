// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the H28 section X dimensions and tolerances in solidcore/src/threads/hose.rs.

namespace TedToolkit.Geometry;

/// <summary>The basic major, pitch and minor diameters of a hose thread, in inches.</summary>
/// <param name="Major">The major diameter.</param>
/// <param name="Pitch">The pitch diameter.</param>
/// <param name="Minor">The minor diameter.</param>
public readonly record struct HoseThreadDiameters(double Major, double Pitch, double Minor);

/// <summary>The basic profile of a hose coupling thread, in inches.</summary>
/// <param name="HoseSize">The nominal hose size associated with this thread.</param>
/// <param name="ThreadsPerInch">The number of threads per inch.</param>
/// <param name="Pitch">The axial pitch of the thread.</param>
/// <param name="Height">The unrounded radial height.</param>
/// <param name="Nipple">The basic largest diameters of the nipple.</param>
/// <param name="Allowance">The clearance on the diameters between nipple and coupling, when tabulated.</param>
/// <param name="Coupling">The basic smallest diameters of the coupling, when tabulated.</param>
public readonly record struct HoseThreadBasicDimensions(HoseNominalSize HoseSize, double ThreadsPerInch, double Pitch, double Height,
    HoseThreadDiameters Nipple, double? Allowance, HoseThreadDiameters? Coupling);

/// <summary>The derivation of a hose coupling limit.</summary>
public enum HoseThreadLimitSource
{
    /// <summary>The handbook tables list the thread and allowance.</summary>
    HandbookTable,
    /// <summary>The handbook construction uses a caller-supplied dimension or allowance.</summary>
    HandbookConstruction,
}

/// <summary>The published and computed minor-diameter maximum of the exceptional nipple, in inches.</summary>
/// <param name="Published">The published largest nipple minor diameter.</param>
/// <param name="Calculated">The ordinary rule's value.</param>
public readonly record struct HoseMinorDiameterCorrection(double Published, double Calculated);

/// <summary>The six size limits for a nipple or coupling, in inches.</summary>
/// <param name="Side">The external nipple or internal coupling.</param>
/// <param name="Diameters">The six major, pitch and minor diameter limits.</param>
/// <param name="Allowance">The diameter allowance.</param>
/// <param name="PitchTolerance">The pitch diameter tolerance shared by both sides.</param>
/// <param name="Source">The source of the dimensions and allowance.</param>
/// <param name="Correction">The published minor-diameter exception when the result uses it.</param>
public readonly record struct HoseThreadClassLimits(ThreadSide Side, ThreadSizeLimits Diameters, double Allowance, double PitchTolerance,
    HoseThreadLimitSource Source, HoseMinorDiameterCorrection? Correction = null);

/// <summary>The components of the H28 hose-thread tolerance, in inches unless indicated otherwise.</summary>
/// <param name="Allowance">The clearance allowance on the diameters.</param>
/// <param name="PitchDiameter">The pitch diameter tolerance of the nipple and coupling.</param>
/// <param name="NippleMajorAndCouplingMinor">The tolerance at the nipple major and coupling minor diameters.</param>
/// <param name="LeadDeviation">The lead deviation over the engagement length consuming half the pitch diameter tolerance.</param>
/// <param name="HalfAngleDeviationMinutes">The deviation in the half angle in arcminutes consuming half the pitch diameter tolerance.</param>
public readonly record struct HoseThreadTolerances(double Allowance, double PitchDiameter, double NippleMajorAndCouplingMinor,
    double LeadDeviation, int HalfAngleDeviationMinutes);

/// <summary>Evaluates H28 hose-coupling dimensions, tolerances and the aggregate NPSH cutting profile.</summary>
public static class HoseThreadGeometry
{
    private const double MillimetresPerInch = 25.4;
    private static readonly ThreadFraction HeightFactor = new(649519, 1000000);
    private static readonly ThreadFraction RootFactor = new(11, 9);
    private static readonly ThreadFraction Two = new(2, 1);

    /// <summary>Computes the NH-style limits from a nipple major diameter, pitch and allowance.</summary>
    public static HoseThreadClassLimits GetNhClassLimits(double nippleMajorInches, double threadsPerInch, double allowanceInches, ThreadSide side)
    {
        if (nippleMajorInches is not (> 0 and <= 100))
            throw new ArgumentOutOfRangeException(nameof(nippleMajorInches), nippleMajorInches, "The nipple diameter must be positive and at most 100 inches.");
        var halves = GetPitchHalves(threadsPerInch);
        var allowance = GetAllowance(allowanceInches);
        var basis = MakeBasic(halves, ThreadFraction.FromPositiveDouble(nippleMajorInches), null, keepPrinted: false);
        return ConstructLimits(side, basis, halves, allowance, HoseThreadLimitSource.HandbookConstruction);
    }

    /// <summary>Computes NPSH-style limits from a compatible NPT nominal size and a supplied allowance.</summary>
    public static HoseThreadClassLimits GetNpshClassLimits(PipeNominalSize pipeSize, double allowanceInches, ThreadSide side)
    {
        var npt = AmericanPipeThreadGeometry.GetListedDimensions(pipeSize);
        var halves = AmericanPipeThreadCatalogue.GetThreadsPerInchHalves(pipeSize);
        var allowance = GetAllowance(allowanceInches);
        var basis = MakeBasic(halves, null, npt.E1, keepPrinted: false);
        return ConstructLimits(side, basis, halves, allowance, HoseThreadLimitSource.HandbookConstruction);
    }

    /// <summary>Gets the H28 table X.6 pitch diameter tolerance, lead deviation and half-angle deviation for a listed pitch.</summary>
    public static HoseThreadTolerances GetTolerances(double threadsPerInch, double allowanceInches)
    {
        var halves = GetPitchHalves(threadsPerInch);
        return GetTolerances(halves, GetAllowance(allowanceInches));
    }

    /// <summary>Builds the aggregate NPSH cutting profile in millimetres, optionally modelled to the handbook limits.</summary>
    public static ThreadGroove GetNpshGroove(HoseThreadSize size, ThreadSide side, bool useHandbookLimits = false)
    {
        CheckSide(side);
        if (size.Series != HoseThreadSeries.Npsh || !size.PipeSize.HasValue)
            throw new KeyNotFoundException("The aggregate thread catalogue has no cutter for this hose designation.");
        var form = GetBasicDimensions(size);
        var isInternal = side == ThreadSide.Internal;
        var coupling = form.Coupling ?? form.Nipple;
        var member = isInternal ? coupling : form.Nipple;
        var (crest, root) = isInternal ? (member.Minor, member.Major) : (member.Major, member.Minor);
        var engagement = (form.Nipple.Major * MillimetresPerInch - coupling.Minor * MillimetresPerInch) / 2;
        var flank = double.DegreesToRadians(30);
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest * MillimetresPerInch, member.Pitch * MillimetresPerInch, root * MillimetresPerInch,
            engagement, form.Pitch * MillimetresPerInch, out var groove))
            throw new ArgumentException("The basic hose dimensions have no cutting groove.");
        if (!useHandbookLimits)
            return groove;
        var fit = GetClassLimits(size, side);
        if (!groove.TryPlaceParallel(fit.Diameters, member.Pitch * MillimetresPerInch, form.Nipple.Major * MillimetresPerInch,
            coupling.Minor * MillimetresPerInch, MillimetresPerInch, out var modelled))
            throw new ArgumentException("The middle of the hose fit has no cutting groove.");
        return modelled;
    }

    internal static HoseThreadBasicDimensions GetBasicDimensions(HoseThreadSize size)
    {
        var row = HoseThreadCatalogue.GetTableRow(size);
        var basis = GetBasic(size, row);
        var allowance = row is { } entry ? new ThreadFraction(entry.AllowanceTenThousandths, 10000) : (ThreadFraction?)null;
        var nipple = new HoseThreadDiameters(basis.Major.ToCheckedDouble(), basis.PitchDiameter.ToCheckedDouble(), basis.Minor.ToCheckedDouble());
        HoseThreadDiameters? coupling = allowance is { } a ? new((basis.Major + a).ToCheckedDouble(), (basis.PitchDiameter + a).ToCheckedDouble(),
            (basis.Minor + a).ToCheckedDouble()) : null;
        return new(size.HoseSize, size.ThreadsPerInch, basis.Pitch.ToCheckedDouble(), basis.Height.ToCheckedDouble(), nipple, allowance?.ToCheckedDouble(), coupling);
    }

    internal static HoseThreadClassLimits GetClassLimits(HoseThreadSize size, ThreadSide side)
    {
        var row = HoseThreadCatalogue.GetTableRow(size) ?? throw new KeyNotFoundException("The hose thread's handbook allowance is unavailable.");
        return ConstructLimits(side, GetBasic(size, row), size.ThreadsPerInchHalves, new(row.AllowanceTenThousandths, 10000), HoseThreadLimitSource.HandbookTable);
    }

    internal static HoseThreadTolerances GetTolerances(HoseThreadSize size)
    {
        var row = HoseThreadCatalogue.GetTableRow(size) ?? throw new KeyNotFoundException("The hose thread's handbook tolerances are unavailable.");
        return GetTolerances(size.ThreadsPerInchHalves, new(row.AllowanceTenThousandths, 10000));
    }

    private static HoseThreadTolerances GetTolerances(uint halves, ThreadFraction allowance)
    {
        var tolerance = GetPitchTolerance(halves);
        var halfTolerance = tolerance / Two;
        var lead = (halfTolerance / new ThreadFraction(1732051, 1000000)).Round(4).ToCheckedDouble();
        var tangent = halfTolerance / (new ThreadFraction(3, halves));
        var angle = (int)Math.Round(double.RadiansToDegrees(Math.Atan(tangent.ToCheckedDouble())) * 60);
        return new(allowance.ToCheckedDouble(), tolerance.ToCheckedDouble(), (Two * tolerance).ToCheckedDouble(), lead, angle);
    }

    private static HoseThreadClassLimits ConstructLimits(ThreadSide side, BasicExact b, uint halves, ThreadFraction allowance, HoseThreadLimitSource standing)
    {
        CheckSide(side);
        var tolerance = GetPitchTolerance(halves);
        var doubleTolerance = Two * tolerance;
        var root = RootFactor * b.Height;
        var externalMinimum = b.PitchDiameter - tolerance;
        var external = new ThreadSizeLimits(Diameter(b.Major - doubleTolerance, b.Major), Diameter(externalMinimum, b.PitchDiameter),
            Diameter((externalMinimum - root).Round(4), b.Minor));
        var couplingMinor = b.Minor + allowance;
        var couplingPitch = b.PitchDiameter + allowance;
        var couplingPitchMaximum = couplingPitch + tolerance;
        var internalLimits = new ThreadSizeLimits(Diameter(b.Major + allowance, (couplingPitchMaximum + root).Round(4)),
            Diameter(couplingPitch, couplingPitchMaximum), Diameter(couplingMinor, couplingMinor + doubleTolerance));
        if (external.GetIssue() != ThreadSizeLimitIssue.None || internalLimits.GetIssue() != ThreadSizeLimitIssue.None)
            throw new ArgumentException("The hose tolerances produce nonpositive or unordered diameters.");
        return new(side, side == ThreadSide.Internal ? internalLimits : external, allowance.ToCheckedDouble(), tolerance.ToCheckedDouble(), standing, b.Correction);
    }

    private static BasicExact GetBasic(HoseThreadSize size, HoseThreadCatalogue.TableRow? row)
    {
        if (size.PipeSize is { } pipeSize)
            return MakeBasic(size.ThreadsPerInchHalves, null, AmericanPipeThreadGeometry.GetListedDimensions(pipeSize).E1, keepPrinted: false);
        if (row?.NippleMajorTenThousandths is not { } units)
            throw new KeyNotFoundException("The nipple form has no listed major diameter.");
        var keep = size.Series == HoseThreadSeries.Nh && size.HoseSize.Sixteenths == 24 && size.ThreadsPerInchHalves == 18;
        return MakeBasic(size.ThreadsPerInchHalves, new ThreadFraction(units, 10000), null, keep);
    }

    private static BasicExact MakeBasic(uint halves, ThreadFraction? major, ThreadFraction? nptGauge, bool keepPrinted)
    {
        var pitch = new ThreadFraction(2, halves);
        var height = pitch * HeightFactor;
        var pitchDiameter = nptGauge?.Round(4) ?? (major!.Value - height).Round(4);
        var tabulatedMajor = major ?? (pitchDiameter + height).Round(4);
        var minor = (pitchDiameter - height).Round(4);
        if (!keepPrinted)
            return new(pitch, height, tabulatedMajor, pitchDiameter, minor);
        var printed = new ThreadFraction(18457, 10000);
        return new(pitch, height, tabulatedMajor, pitchDiameter, printed, new(printed.ToCheckedDouble(), minor.ToCheckedDouble()));
    }

    private static ThreadFraction GetPitchTolerance(uint halves)
    {
        var units = halves switch
        {
            23 => 85, 16 or 18 => 111, 28 => 70, 15 => 160, 12 => 180, 8 => 250,
            _ => throw new KeyNotFoundException("The handbook has no hose-thread tolerance for this pitch."),
        };
        return new(units, 10000);
    }

    private static uint GetPitchHalves(double tpi)
    {
        if (tpi is not (> 0 and <= 100))
            throw new ArgumentOutOfRangeException(nameof(tpi), tpi, "The threads-per-inch count must be positive and at most 100.");
        var halves = 2 * tpi;
        if (Math.Truncate(halves) != halves)
            throw new KeyNotFoundException("The threads-per-inch count is not a half-integer hose pitch.");
        return (uint)halves;
    }

    private static ThreadFraction GetAllowance(double value)
    {
        if (value is not (> -1 and <= 1))
            throw new ArgumentOutOfRangeException(nameof(value), value, "The clearance allowance must be at most one inch.");
        if (value < 0)
            throw new ArgumentException("The clearance allowance cannot be negative.", nameof(value));
        return value == 0 ? new(0, 1) : ThreadFraction.FromPositiveDouble(value);
    }

    private static ThreadDiameterLimits Diameter(ThreadFraction min, ThreadFraction max) => new(min.ToCheckedDouble(), max.ToCheckedDouble());

    private static void CheckSide(ThreadSide side)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
    }

    private readonly record struct BasicExact(ThreadFraction Pitch, ThreadFraction Height, ThreadFraction Major,
        ThreadFraction PitchDiameter, ThreadFraction Minor, HoseMinorDiameterCorrection? Correction = null);
}
