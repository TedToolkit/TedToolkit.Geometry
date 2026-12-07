// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the construction in solidcore/src/threads/custom.rs.

using System.Diagnostics.CodeAnalysis;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>The basic profile used to construct a custom screw thread.</summary>
public enum CustomThreadForm
{
    /// <summary>A symmetric V with a specified included angle.</summary>
    V,
    /// <summary>A 30-degree trapezoid.</summary>
    Trapezoidal,
    /// <summary>A 29-degree general-purpose Acme thread.</summary>
    Acme,
    /// <summary>A metric buttress thread with 3-degree and 30-degree flanks.</summary>
    MetricButtress,
    /// <summary>An inch buttress thread with 7-degree and 45-degree flanks.</summary>
    InchButtress,
    /// <summary>A square thread with no flank inclination.</summary>
    Square,
}

/// <summary>The profile and, for a V, its included angle in degrees.</summary>
public readonly record struct CustomThreadProfile(CustomThreadForm Form, double? IncludedAngleDegrees = null);

/// <summary>The basic diameters, external thread height and optional trapezoidal crest clearance in millimetres.</summary>
public readonly record struct CustomThreadDimensions(double MajorDiameter, double Pitch, double PitchDiameter, double ExternalRootDiameter,
    double InternalMinorDiameter, double InternalRootDiameter, double ExternalThreadHeight, double? CrestClearance);

/// <summary>Identifies why a custom thread request could not be constructed.</summary>
public enum CustomThreadRefusalKind
{
    /// <summary>The operation succeeded.</summary>
    None,
    /// <summary>A supplied number was not finite.</summary>
    Nonfinite,
    /// <summary>A supplied dimension was outside its supported range.</summary>
    OutOfRange,
    /// <summary>The requested geometry or designation was invalid.</summary>
    Invalid,
    /// <summary>The designation or profile token did not identify a supported custom thread form.</summary>
    NotFound,
    /// <summary>The designation's exact number could not be represented.</summary>
    Arithmetic,
}

/// <summary>A failed construction or parse with diagnostic text or numeric bounds when available.</summary>
/// <param name="Kind">The failed check.</param>
/// <param name="ParameterName">The associated parameter, if any.</param>
/// <param name="Value">The supplied finite value for an out-of-range input.</param>
/// <param name="ExclusiveMinimum">The excluded lower bound of the accepted range.</param>
/// <param name="InclusiveMaximum">The included upper bound of the accepted range.</param>
/// <param name="Detail">The reason a profile or designation was invalid or unrecognized.</param>
public readonly record struct CustomThreadRefusal(CustomThreadRefusalKind Kind, string? ParameterName = null, double? Value = null,
    double? ExclusiveMinimum = null, double? InclusiveMaximum = null, string? Detail = null);

/// <summary>A custom screw thread's nominal geometry and canonical designation.</summary>
/// <remarks>Dimensions are in millimetres. Designations hold dimensions and V angles to six decimal places.</remarks>
public sealed partial class CustomThread
{
    private const double MaximumDiameter = 10_000;
    private const ulong UnitsPerMillimetre = 1_000_000;
    private const double MillimetresPerInch = 25.4;
    private const string DiameterParameter = "majorDiameterMillimetres";
    private const string PitchParameter = "pitchMillimetres";
    private const string AngleParameter = "includedAngleDegrees";
    private const string AngleRange = "a custom V thread's included angle is from 20 to 90 degrees";
    private readonly ulong _majorNanometres;
    private readonly ulong _pitchNanometres;

    private CustomThread(CustomThreadProfile profile, ulong majorNanometres, ulong pitchNanometres, CustomThreadDimensions dimensions)
    {
        Profile = profile;
        _majorNanometres = majorNanometres;
        _pitchNanometres = pitchNanometres;
        Dimensions = dimensions;
    }

    /// <summary>The validated profile with its V angle rounded to the nearest millionth of a degree.</summary>
    public CustomThreadProfile Profile { get; }

    /// <summary>The basic construction at this thread's exact designation size.</summary>
    public CustomThreadDimensions Dimensions { get; }

    /// <summary>The two flank inclinations in degrees from the normal to the axis, pressure flank first for a buttress.</summary>
    /// <remarks>The square profile has no pair of flank inclinations.</remarks>
    public (double Pressure, double Clearance)? FlankAnglesDegrees => Profile.Form switch
    {
        CustomThreadForm.V => (Profile.IncludedAngleDegrees!.Value / 2, Profile.IncludedAngleDegrees.Value / 2),
        CustomThreadForm.Trapezoidal => (15, 15),
        CustomThreadForm.Acme => (14.5, 14.5),
        CustomThreadForm.MetricButtress => (3, 30),
        CustomThreadForm.InchButtress => (7, 45),
        _ => null,
    };

    /// <summary>The compact profile token, such as <c>V60</c>, <c>Tr</c> or <c>Square</c>.</summary>
    public string ProfileToken => Profile.Form == CustomThreadForm.V ? "V" + FormatAngle(Profile) : Symbol(Profile.Form);

    /// <summary>The invariant spelling of this designation, with no trailing fractional zeros.</summary>
    public string Designation
    {
        get
        {
            var size = FormatMillionths(_majorNanometres) + "x" + FormatMillionths(_pitchNanometres);
            return Profile.Form == CustomThreadForm.V ? $"Custom {size}x{FormatAngle(Profile)}" : $"Custom {ProfileToken}{size}";
        }
    }

    /// <summary>Constructs a custom thread at the supplied dimensions rounded to whole nanometres.</summary>
    /// <returns>True when the dimensions make a thread. The refusal describes an invalid input or geometry.</returns>
    public static bool TryCreate(CustomThreadProfile profile, double majorDiameterMillimetres, double pitchMillimetres,
        [NotNullWhen(true)] out CustomThread? thread, out CustomThreadRefusal refusal)
    {
        thread = null;
        return TryNormalize(profile, out var normalized, out refusal)
            && CheckSize(majorDiameterMillimetres, pitchMillimetres, out refusal)
            && TryCreateQuantized(normalized, Quantize(majorDiameterMillimetres), Quantize(pitchMillimetres), out thread, out refusal);
    }

    /// <summary>Computes basic dimensions at the supplied sizes without rounding the lengths to a designation.</summary>
    public static bool TryGetBasicDimensions(CustomThreadProfile profile, double majorDiameterMillimetres, double pitchMillimetres,
        out CustomThreadDimensions dimensions, out CustomThreadRefusal refusal)
    {
        dimensions = default;
        return TryNormalize(profile, out var normalized, out refusal)
            && TryCompute(normalized, majorDiameterMillimetres, pitchMillimetres, out dimensions, out refusal);
    }

    /// <inheritdoc cref="Designation"/>
    public override string ToString() => Designation;

    private static bool TryCreateQuantized(CustomThreadProfile profile, ulong major, ulong pitch,
        [NotNullWhen(true)] out CustomThread? thread, out CustomThreadRefusal refusal)
    {
        if (TryCompute(profile, ToMillimetres(major), ToMillimetres(pitch), out var dimensions, out refusal))
        {
            thread = new(profile, major, pitch, dimensions);
            return true;
        }
        thread = null;
        return false;
    }

    private static bool TryNormalize(CustomThreadProfile profile, out CustomThreadProfile normalized, out CustomThreadRefusal refusal)
    {
        normalized = profile;
        refusal = default;
        if (!Enum.IsDefined(profile.Form))
        {
            refusal = new(CustomThreadRefusalKind.Invalid, nameof(profile), Detail: "the custom thread form is unrecognized");
            return false;
        }

        if (profile.Form != CustomThreadForm.V)
        {
            if (profile.IncludedAngleDegrees is null)
                return true;
            refusal = new(CustomThreadRefusalKind.Invalid, AngleParameter, Detail: "an included angle can only be specified for a V profile");
            return false;
        }

        if (profile.IncludedAngleDegrees is not { } angle)
        {
            refusal = Invalid(AngleRange);
            return false;
        }
        if (!double.IsFinite(angle))
        {
            refusal = new(CustomThreadRefusalKind.Nonfinite, AngleParameter);
            return false;
        }
        var rounded = Math.Round(angle * UnitsPerMillimetre, MidpointRounding.AwayFromZero);
        if (rounded is < 20_000_000 or > 90_000_000)
        {
            refusal = Invalid(AngleRange);
            return false;
        }
        normalized = new(CustomThreadForm.V, rounded / UnitsPerMillimetre);
        return true;
    }

    private static bool TryCompute(CustomThreadProfile profile, double diameter, double pitch, out CustomThreadDimensions dimensions,
        out CustomThreadRefusal refusal)
    {
        dimensions = default;
        if (!CheckSize(diameter, pitch, out refusal))
            return false;

        double pitchDiameter, externalRoot, internalMinor, internalRoot;
        double? crestClearance = null;
        switch (profile.Form)
        {
            case CustomThreadForm.V:
                var halfAngle = double.DegreesToRadians(profile.IncludedAngleDegrees!.Value) / 2;
                var triangleHeight = pitch / (2 * Math.Tan(halfAngle));
                pitchDiameter = diameter - .75 * triangleHeight;
                externalRoot = diameter - 1.25 * triangleHeight;
                internalMinor = externalRoot;
                internalRoot = diameter;
                break;
            case CustomThreadForm.Trapezoidal:
                var clearance = TrapezoidalThreadGeometry.GetCrestClearance(pitch)!.Value;
                crestClearance = clearance;
                pitchDiameter = diameter - .5 * pitch;
                externalRoot = diameter - pitch - 2 * clearance;
                internalMinor = diameter - pitch;
                internalRoot = diameter + 2 * clearance;
                break;
            case CustomThreadForm.Acme:
                var height = .5 * pitch;
                var diametricalClearance = AcmeThreadGeometry.GetCrestClearance(MillimetresPerInch / pitch) * MillimetresPerInch;
                pitchDiameter = diameter - height;
                externalRoot = diameter - 2 * height - diametricalClearance;
                internalMinor = diameter - 2 * height;
                internalRoot = diameter + diametricalClearance;
                break;
            case CustomThreadForm.MetricButtress:
                pitchDiameter = diameter - .75 * pitch;
                externalRoot = diameter - 2 * .86777 * pitch;
                internalMinor = diameter - 1.5 * pitch;
                internalRoot = diameter;
                if (externalRoot <= 0)
                {
                    refusal = Invalid("the pitch is too coarse for the diameter");
                    return false;
                }
                break;
            case CustomThreadForm.InchButtress:
                var engagementHeight = .6 * pitch;
                pitchDiameter = diameter - engagementHeight;
                externalRoot = diameter - 1.32542 * pitch;
                internalMinor = diameter - 2 * engagementHeight;
                internalRoot = diameter + .12542 * pitch;
                break;
            default:
                var depth = .5 * pitch;
                pitchDiameter = diameter - depth;
                externalRoot = diameter - 2 * depth;
                internalMinor = externalRoot;
                internalRoot = diameter;
                break;
        }

        if (externalRoot <= 0 || internalMinor <= 0)
        {
            refusal = Invalid("the pitch is too coarse for the diameter: the minor diameter would not be above zero");
            return false;
        }
        if (externalRoot >= pitchDiameter || internalMinor >= pitchDiameter || pitchDiameter >= diameter)
        {
            refusal = Invalid("the pitch is too fine for the diameter: the basic diameters would not be in order");
            return false;
        }
        dimensions = new(diameter, pitch, pitchDiameter, externalRoot, internalMinor, internalRoot, (diameter - externalRoot) / 2, crestClearance);
        return true;
    }

    private static bool CheckSize(double diameter, double pitch, out CustomThreadRefusal refusal) =>
        CheckLength(DiameterParameter, diameter, MaximumDiameter, out refusal)
        && CheckLength(PitchParameter, pitch, diameter, out refusal);

    private static bool CheckLength(string parameter, double length, double maximum, out CustomThreadRefusal refusal)
    {
        refusal = !double.IsFinite(length) ? new(CustomThreadRefusalKind.Nonfinite, parameter)
            : length <= 0 || length > maximum ? new(CustomThreadRefusalKind.OutOfRange, parameter, length, 0, maximum)
            : default;
        return refusal.Kind == CustomThreadRefusalKind.None;
    }

    private static CustomThreadRefusal Invalid(string detail) => new(CustomThreadRefusalKind.Invalid, Detail: detail);
    private static ulong Quantize(double length) => (ulong)Math.Round(length * UnitsPerMillimetre, MidpointRounding.AwayFromZero);
    private static double ToMillimetres(ulong length) => (double)length / UnitsPerMillimetre;
    private static string FormatAngle(CustomThreadProfile profile) => profile.IncludedAngleDegrees!.Value.ToString("0.######", CultureInfo.InvariantCulture);
    private static string FormatMillionths(ulong value) => ((decimal)value / UnitsPerMillimetre).ToString("0.######", CultureInfo.InvariantCulture);
}
