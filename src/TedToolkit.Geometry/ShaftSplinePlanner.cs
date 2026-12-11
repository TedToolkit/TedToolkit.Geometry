// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts shaft_spline.rs in the pinned SolidCore kernel.

using System.Collections.Immutable;
using static TedToolkit.Geometry.ShaftSplinePlanRefusal;

namespace TedToolkit.Geometry;

/// <summary>Why the planner refused a shaft spline request.</summary>
public enum ShaftSplinePlanRefusal
{
    /// <summary>A dimension required by the selected form is missing.</summary>
    Required,
    /// <summary>A supplied number is not finite.</summary>
    Nonfinite,
    /// <summary>A dimension is outside its accepted range.</summary>
    OutOfRange,
    /// <summary>A hub diameter was supplied for a shaft-only build.</summary>
    HubDiameterWithoutHub,
    /// <summary>A build that includes a hub requires its outside diameter.</summary>
    HubDiameterRequired,
    /// <summary>The proposed hub would leave insufficient material outside the tooth spaces.</summary>
    InsufficientHubRim,
    /// <summary>A key angle requires a master spline form.</summary>
    MasterAngleWithoutForm,
    /// <summary>The input is too large or otherwise unsuitable as a cutter diameter.</summary>
    InvalidCutterDiameter,
    /// <summary>The cutter does not reach past the depth of its tooth space.</summary>
    CutterTooSmall,
    /// <summary>A chamfer angle or radial setback requires an axial setback.</summary>
    ChamferShapeWithoutSize,
    /// <summary>A chamfer with a radial setback cannot also specify an angle.</summary>
    ConflictingChamferShape,
    /// <summary>The chosen profile has no suitable corner at which to omit a tooth.</summary>
    NoMasterToothCorner,
    /// <summary>The chosen profile has no suitable corner at which to make a wide tooth.</summary>
    NoMasterSpaceCorner,
    /// <summary>A tooth shape, a fit, or an outline check failed.</summary>
    InvalidGeometry,
    /// <summary>A geometric bound could not be certified within the configured tolerance.</summary>
    GeometryUnproved,
}

/// <summary>A failed planning check with the applicable parameter name and numerical guidance.</summary>
public sealed partial class ShaftSplinePlanException : InvalidOperationException
{
    internal ShaftSplinePlanException(ShaftSplinePlanRefusal reason, string? parameterName = null, double? value = null,
        double? minimum = null, double? maximum = null, string? requiredUnit = null, string? detail = null, Exception? inner = null)
        : base(DescribeRefusal(reason, parameterName, value, minimum, maximum, requiredUnit, detail) ?? MessageFor(reason, parameterName, detail), inner) =>
        (Reason, ParameterName, Value, Minimum, Maximum, RequiredUnit, Detail) =
        (reason, parameterName, value, minimum, maximum, requiredUnit, detail);

    /// <summary>The failed condition.</summary>
    public ShaftSplinePlanRefusal Reason { get; }
    /// <summary>The parameter responsible for the refusal, when identifiable.</summary>
    public string? ParameterName { get; }
    /// <summary>The rejected value, when it was available.</summary>
    public double? Value { get; }
    /// <summary>The lower threshold associated with the refusal, when available.</summary>
    public double? Minimum { get; }
    /// <summary>The upper threshold associated with the refusal, when available.</summary>
    public double? Maximum { get; }
    /// <summary>The units or measurement convention of a required dimension.</summary>
    public string? RequiredUnit { get; }
    /// <summary>The underlying geometric refusal or related parameter, when applicable.</summary>
    public string? Detail { get; }

    private static string MessageFor(ShaftSplinePlanRefusal reason, string? parameter, string? detail) =>
        $"The shaft spline plan was refused ({reason}){(parameter is null ? "" : $" for {parameter}")}{(detail is null ? "." : $". {detail}.")}";
}

/// <summary>Plans the shaft and hub outlines, clearances and tool positions for a splined connection.</summary>
public static partial class ShaftSplinePlanner
{
    /// <summary>The minimum splined length in millimetres.</summary>
    public const double MinimumLength = 1e-3;

    /// <summary>Resolves a shaft spline request before cutting or building any bodies.</summary>
    /// <exception cref="ShaftSplinePlanException">A required dimension, geometry check, or cutter check fails.</exception>
    public static ShaftSplinePlan CreatePlan(ShaftSplineParameters parameters)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        var p = parameters;
        Number(p.Length, nameof(p.Length));
        if (!(p.Length is >= MinimumLength and <= ToothOutline.MaximumLength))
            throw new ShaftSplinePlanException(OutOfRange, nameof(p.Length), p.Length, MinimumLength, ToothOutline.MaximumLength);
        if (p.Target is not ShaftSplineTarget.Shaft and not ShaftSplineTarget.Hub and not ShaftSplineTarget.Both)
            throw new ArgumentOutOfRangeException(nameof(p.Target));
        var makesHub = p.Target != ShaftSplineTarget.Shaft;
        if (!makesHub && p.HubDiameter.HasValue)
            throw new ShaftSplinePlanException(HubDiameterWithoutHub, nameof(p.HubDiameter));
        var hubDiameter = Number(p.HubDiameter, nameof(p.HubDiameter));
        if (makesHub && !hubDiameter.HasValue)
            throw new ShaftSplinePlanException(HubDiameterRequired, nameof(p.HubDiameter));
        if (!p.Master.HasValue && p.MasterAngleDegrees.HasValue)
            throw new ShaftSplinePlanException(MasterAngleWithoutForm, nameof(p.MasterAngleDegrees));
        var masterAngle = Number(p.MasterAngleDegrees, nameof(p.MasterAngleDegrees)) ?? 0;
        if (!(Math.Abs(masterAngle) <= MasterSpline.MaximumAngleDegrees))
            throw new ShaftSplinePlanException(OutOfRange, nameof(p.MasterAngleDegrees), masterAngle,
                -MasterSpline.MaximumAngleDegrees, MasterSpline.MaximumAngleDegrees);
        var cutter = Number(p.CutterDiameter, nameof(p.CutterDiameter));
        ValidateChamferSize(p.EndChamfer, nameof(p.EndChamfer));
        ValidateChamferSize(p.EntryChamfer, nameof(p.EntryChamfer));
        var endChamfer = ResolveChamfer(p.EndChamfer, nameof(p.EndChamfer));
        var entryChamfer = ResolveChamfer(p.EntryChamfer, nameof(p.EntryChamfer));

        var (pair, dimensions) = p.Form switch
        {
            ShaftSplineForm.Involute => CreateInvolutePair(p),
            ShaftSplineForm.Straight or ShaftSplineForm.Serration => CreateStraightPair(p),
            _ => throw new ArgumentOutOfRangeException(nameof(p.Form)),
        };
        if (cutter is { } diameter)
        {
            var root = pair.First.Outline.MinimumRadius;
            var top = pair.First.Outline.MaximumRadius;
            var margin = GetToolMargin(top - root);
            _ = GetCutterRadius(diameter, root, top + margin, margin);
        }
        if (hubDiameter is { } outerDiameter)
            CheckHubRim(outerDiameter, dimensions);

        MasterSplineResult? master = null;
        if (p.Master is { } form)
        {
            master = PlaceMaster(pair, form, masterAngle);
            pair = master.Pair;
            dimensions = dimensions with { AssemblyPositions = 1, MasterToothIndex = master.Placement.ToothIndex,
                MasterTurnDegrees = double.RadiansToDegrees(master.Placement.RotationRadians) };
        }
        var pitch = Math.Tau / p.ToothCount;
        var skipped = master?.Placement.ToothIndex;
        var turn = master?.Placement.RotationRadians ?? 0;
        var reference = skipped is { } index ? turn + pitch * ((index + p.ToothCount / 2) % p.ToothCount) : 0;
        var hubArc = master?.HubArc is { } arc ? arc with { StartAngle = arc.StartAngle + pair.SecondStartAngle,
            EndAngle = arc.EndAngle + pair.SecondStartAngle } : (MasterSplineArc?)null;
        var firstSpace = skipped == 0 ? 1 : 0;
        var spaces = ImmutableArray.CreateBuilder<ShaftSplineSpacedTooth>(p.ToothCount - (skipped.HasValue ? 1 : 0));
        for (var i = 0; i < p.ToothCount; i++)
            if (i != skipped)
                spaces.Add(new(i, turn + pitch * i));
        return new(p, pair, dimensions, master, pitch, reference, hubArc, endChamfer, entryChamfer,
            turn + pitch * (firstSpace + .5), turn + pitch * firstSpace, spaces.MoveToImmutable());
    }

    /// <summary>Gets the involute module that puts the tooth tips on a given circle, if representable.</summary>
    public static double? GetModuleForMajorRadius(double toothCount, double addendum, double profileShift, double radius)
    {
        var across = toothCount + 2 * (addendum + profileShift);
        var module = 2 * radius / across;
        return across > 0 && double.IsFinite(across) && module > 0 && double.IsFinite(module) ? module : null;
    }

    /// <summary>Gets the radius tolerance used to match a spline to an existing shaft or bore.</summary>
    public static double GetSameSizeTolerance(double radius) => double.MaxNumber(1e-3 * radius, 1e-3);

    /// <summary>Fits an omitted or nearly matching major size to the given shaft radius.</summary>
    public static ShaftSplineParameters FitToShaft(ShaftSplineParameters parameters, double radius)
    {
        ArgumentNullException.ThrowIfNull(parameters);
        var sizeTolerance = GetSameSizeTolerance(radius);
        return parameters.Form switch
        {
            ShaftSplineForm.Involute => FitModule(),
            ShaftSplineForm.Straight or ShaftSplineForm.Serration => parameters.MajorDiameter is not { } diameter ||
                Math.Abs(diameter / 2 - radius) <= sizeTolerance ? parameters with { MajorDiameter = 2 * radius } : parameters,
            _ => throw new ArgumentOutOfRangeException(nameof(parameters.Form)),
        };

        ShaftSplineParameters FitModule()
        {
            var addendum = parameters.Addendum ?? .5;
            var shift = parameters.ProfileShift ?? 0;
            if (parameters.Module is { } module && !(Math.Abs(module * (parameters.ToothCount / 2d + addendum + shift) - radius) <= sizeTolerance))
                return parameters;
            return parameters with { Module = GetModuleForMajorRadius(parameters.ToothCount, addendum, shift, radius) };
        }
    }

    /// <summary>Gets the allowance by which a cutting surface extends past the faces of a tooth space.</summary>
    public static double GetToolMargin(double depth) => Math.Max(.1 * double.MaxNumber(depth, 0), 1e-3);

    /// <summary>Checks the diameter of a tooth-space cutter and returns its radius.</summary>
    public static double GetCutterRadius(double diameter, double rootRadius, double outerReach, double margin)
    {
        var name = nameof(ShaftSplineParameters.CutterDiameter);
        if (!(double.IsFinite(diameter) && diameter <= ToothOutline.MaximumLength))
            throw new ShaftSplinePlanException(InvalidCutterDiameter, name, diameter, maximum: ToothOutline.MaximumLength);
        var minimum = outerReach - rootRadius + margin;
        if (!(diameter / 2 > minimum))
            throw new ShaftSplinePlanException(CutterTooSmall, name, diameter, 2 * minimum);
        return diameter / 2;
    }

    private static void CheckHubRim(double diameter, ShaftSplineDimensions dimensions)
    {
        var major = dimensions.HubMajorDiameter / 2;
        var minor = dimensions.ShaftMinorDiameter / 2;
        var least = major + .5 * Math.Max(0, major - minor);
        var name = nameof(ShaftSplineParameters.HubDiameter);
        if (diameter > ToothOutline.MaximumLength)
            throw new ShaftSplinePlanException(OutOfRange, name, diameter, maximum: ToothOutline.MaximumLength);
        if (!(diameter / 2 > least))
            throw new ShaftSplinePlanException(InsufficientHubRim, name, diameter, Math.Ceiling(2 * least * 100 - 1e-6) / 100);
    }

    private static MasterSplineResult PlaceMaster(ToothPair pair, MasterSplineForm form, double angle)
    {
        try { return MasterSpline.Create(pair, form, angle); }
        catch (MasterSplineException error)
        {
            var reason = error.Reason switch
            {
                MasterSplineRefusal.MissingSmallestJoint => NoMasterToothCorner,
                MasterSplineRefusal.MissingLargestJoint => NoMasterSpaceCorner,
                _ => InvalidGeometry,
            };
            throw new ShaftSplinePlanException(reason, nameof(ShaftSplineParameters.Master), detail: error.Reason.ToString(), inner: error);
        }
        catch (ToothOutlineException error)
        {
            throw WrapOutline(error);
        }
    }

    private static void ValidateChamferSize(ShaftSplineChamferParameters chamfer, string name)
    {
        if (Number(chamfer.AxialSetback, name) is { } size && !(size is >= 0 and <= ToothOutline.MaximumLength))
            throw new ShaftSplinePlanException(OutOfRange, name, size, 0, ToothOutline.MaximumLength);
    }

    private static ShaftSplineChamferSize? ResolveChamfer(ShaftSplineChamferParameters chamfer, string name)
    {
        var distanceName = $"{name}.{nameof(chamfer.RadialSetback)}";
        var angleName = $"{name}.{nameof(chamfer.AngleDegrees)}";
        var (size, radial, angle) = chamfer;
        if (!size.HasValue && (radial.HasValue || angle.HasValue))
            throw new ShaftSplinePlanException(ChamferShapeWithoutSize, radial.HasValue ? distanceName : angleName, detail: name);
        if (radial.HasValue && angle.HasValue)
            throw new ShaftSplinePlanException(ConflictingChamferShape, distanceName, detail: angleName);
        if (radial is { } across && !(across is > 0 and <= ToothOutline.MaximumLength))
            throw new ShaftSplinePlanException(OutOfRange, distanceName, across, 0, ToothOutline.MaximumLength);
        if (angle is { } degrees && !(degrees is > 0 and < 90))
            throw new ShaftSplinePlanException(OutOfRange, angleName, degrees, 0, 90);
        return size is > 0 ? new(size.Value, radial ?? (angle is { } theta ? size.Value * Math.Tan(double.DegreesToRadians(theta)) : size.Value)) : null;
    }

    private static double? Number(double? value, string parameter)
    {
        if (value is { } number && !double.IsFinite(number))
            throw new ShaftSplinePlanException(Nonfinite, parameter, number);
        return value;
    }

    private static double RequiredNumber(double? value, string parameter, string unit) =>
        Number(value, parameter) ?? throw new ShaftSplinePlanException(Required, parameter, requiredUnit: unit);

    private static ToothPair PairOf(ToothOutline shaft, ToothOutline hub) => new(new(shaft, ToothMaterialSide.Inside, default),
        new(hub, ToothMaterialSide.Outside, default), 1, 0, shaft.PitchAngle);
}
