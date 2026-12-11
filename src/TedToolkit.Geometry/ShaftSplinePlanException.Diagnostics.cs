// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SplineQuantity, RequiredUnit, PlanRefusal and plain from solidcore/src/error/teeth.rs.

using System.Globalization;
using static TedToolkit.Geometry.ShaftSplinePlanRefusal;

namespace TedToolkit.Geometry;

public sealed partial class ShaftSplinePlanException
{
    private static string? DescribeRefusal(ShaftSplinePlanRefusal reason, string? parameter, double? value,
        double? minimum, double? maximum, string? unit, string? detail)
    {
        var name = Quantity(parameter);
        var chamfer = parameter?.Split('.')[0];
        var chamferName = Quantity(chamfer);
        return reason switch
        {
            Nonfinite when name is not null => $"{name} must be a number",
            Required when name is not null && unit is not null => $"{name} is required ({UnitWords(unit)})",
            HubDiameterWithoutHub => "the hub's outside diameter is for a hub that is made: give it only when a hub is made",
            HubDiameterRequired => "the hub's outside diameter is required to make the hub (mm)",
            InsufficientHubRim when minimum is double rim => $"the hub's outside diameter leaves no rim around the hub's teeth: it must be more than {Plain(rim)} mm",
            InvalidCutterDiameter when maximum is double most => $"the cutter's diameter must be a number of at most {Plain(most)} mm",
            CutterTooSmall when minimum is double reach => $"the cutter's diameter must be more than {Plain(reach)} mm: the cutter's radius must reach past the depth of the teeth",
            MasterAngleWithoutForm => "the master spline's angle is where the master spline sits: give it only with a master spline",
            NoMasterToothCorner => "the master spline: a tooth cannot be left out of these teeth: no corner of the teeth lies on the smallest circle: no tooth or space can be closed there; make a wide tooth instead, or make the shaft's root rounds and the hub's tip rounds smaller",
            NoMasterSpaceCorner => "the master spline: a wide tooth cannot be made on these teeth: no corner of the teeth lies on the largest circle: the tops of the teeth and the bottoms of the spaces need a flat part to join; leave a tooth out instead, or use plain or chamfered tip corners and smaller root rounds in the hub",
            ChamferShapeWithoutSize when Quantity(detail) is { } missing => $"{name} shapes {missing}: give it only with {missing}",
            ConflictingChamferShape when Quantity(detail) is { } angle => $"{name} and {angle} both set how far {chamferName} reaches across the end: give one of them, not both",
            OutOfRange when name is not null && value is double number => RangeWords(parameter!, name, number, minimum, maximum),
            _ => null,
        };
    }

    private static string? RangeWords(string parameter, string name, double value, double? minimum, double? maximum)
    {
        var text = Plain(value);
        if (parameter == nameof(ShaftSplineParameters.MasterAngleDegrees))
            return $"{name} must be from -360 to 360 (degrees), not {text}";
        if (parameter.EndsWith(".AngleDegrees", StringComparison.Ordinal))
            return double.IsFinite(value) ? $"{name} must be more than 0 and less than 90 (degrees), not {text}" :
                $"{name} must be a number of more than 0 and less than 90 (degrees)";
        if (maximum is not double upper)
            return null;
        var most = Plain(upper);
        if (parameter == nameof(ShaftSplineParameters.HubDiameter))
            return $"{name} must be at most {most} mm, not {text}";
        if (parameter.EndsWith(".RadialSetback", StringComparison.Ordinal))
            return double.IsFinite(value) ? $"{name} must be more than 0 and at most {most} mm, not {text}" :
                $"{name} must be a number of more than 0 and at most {most} mm";
        if (minimum is not double lower)
            return null;
        if (parameter is nameof(ShaftSplineParameters.Length) or nameof(ShaftSplineParameters.EndChamfer) or nameof(ShaftSplineParameters.EntryChamfer))
            return $"{name} must be from {Plain(lower)} to {most} mm, not {text}";
        if (!double.IsFinite(value))
            return $"{name} must be a number";
        if (value > upper)
            return $"{name} must be at most {most}, not {text}";
        if (value == upper)
            return $"{name} must be less than {most}";
        if (lower is > 0 and < 1e-4)
            lower = 0;
        return value < 0 && lower == 0 ? $"{name} cannot be negative, not {text}" :
            $"{name} must be more than {Plain(lower)}, not {text}";
    }

    private static string Plain(double value)
    {
        if (value == 0)
            return "0";
        var text = value.ToString("F6", CultureInfo.InvariantCulture).TrimEnd('0').TrimEnd('.');
        if (text is not ("0" or "-0"))
            return text;
        // A finite nonzero value that rounded to zero here is below 5e-7.
        var scientific = value.ToString("R", CultureInfo.InvariantCulture);
        int exponent = scientific.IndexOf('E');
        return exponent < 0 ? scientific : scientific[..exponent] + "e" +
            int.Parse(scientific.AsSpan(exponent + 1), CultureInfo.InvariantCulture).ToString(CultureInfo.InvariantCulture);
    }

    private static string UnitWords(string unit) => unit switch
    {
        "mm total on the pitch circle" => "mm, both sides together on the pitch circle",
        "mm each side perpendicular to the flank" => "mm on each side, square to the flanks",
        "mm down the flank" => "mm, the chamfer's length down the flank",
        "mm round radius" => "mm, the round's radius",
        _ => unit,
    };

    private static string? Quantity(string? parameter) => parameter switch
    {
        nameof(ShaftSplineParameters.ToothCount) => "the count of teeth",
        nameof(ShaftSplineParameters.Length) => "the splined length",
        nameof(ShaftSplineParameters.Module) => "the module",
        nameof(ShaftSplineParameters.PressureAngleDegrees) => "the pressure angle",
        nameof(ShaftSplineParameters.Addendum) => "the addendum",
        nameof(ShaftSplineParameters.Dedendum) => "the dedendum",
        nameof(ShaftSplineParameters.RootFillet) => "the root fillet",
        nameof(ShaftSplineParameters.ProfileShift) => "the profile shift",
        nameof(ShaftSplineParameters.Thinning) => "the thinning",
        nameof(ShaftSplineParameters.HubAddendum) => "the hub's addendum",
        nameof(ShaftSplineParameters.TipClearance) => "the tip clearance",
        nameof(ShaftSplineParameters.FormClearance) => "the form clearance",
        nameof(ShaftSplineParameters.MajorDiameter) => "the major diameter",
        nameof(ShaftSplineParameters.MinorDiameter) => "the minor diameter",
        nameof(ShaftSplineParameters.ToothWidth) => "the tooth width",
        nameof(ShaftSplineParameters.FlankAngleDegrees) => "the flank angle",
        nameof(ShaftSplineParameters.RootRound) => "the root round",
        nameof(ShaftSplineParameters.TipSize) => "the size of the tip corners",
        nameof(ShaftSplineParameters.MajorClearance) => "the major clearance",
        nameof(ShaftSplineParameters.MinorClearance) => "the minor clearance",
        nameof(ShaftSplineParameters.HubTipRound) => "the round on the hub's tips",
        nameof(ShaftSplineParameters.SideClearance) => "the side clearance",
        nameof(ShaftSplineParameters.HubRootRound) => "the round at the hub's roots",
        nameof(ShaftSplineParameters.HubDiameter) => "the hub's outside diameter",
        nameof(ShaftSplineParameters.Master) => "the master spline",
        nameof(ShaftSplineParameters.MasterAngleDegrees) => "the master spline's angle",
        nameof(ShaftSplineParameters.CutterDiameter) => "the cutter's diameter",
        nameof(ShaftSplineParameters.EndChamfer) => "the end chamfer",
        nameof(ShaftSplineParameters.EntryChamfer) => "the entry chamfer",
        "EndChamfer.RadialSetback" => "the end chamfer's second distance",
        "EndChamfer.AngleDegrees" => "the end chamfer's angle",
        "EntryChamfer.RadialSetback" => "the entry chamfer's second distance",
        "EntryChamfer.AngleDegrees" => "the entry chamfer's angle",
        _ => null,
    };
}
