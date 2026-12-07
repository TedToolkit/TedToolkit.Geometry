// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the profile and diagnostic routing in SolidCore's shaft_spline.rs.

using static TedToolkit.Geometry.ShaftSplinePlanRefusal;

namespace TedToolkit.Geometry;

public static partial class ShaftSplinePlanner
{
    private static (ToothPair Pair, ShaftSplineDimensions Dimensions) CreateInvolutePair(ShaftSplineParameters p)
    {
        var module = RequiredNumber(p.Module, nameof(p.Module), "mm");
        var shaft = new InvoluteShaftProfile(module, p.ToothCount, Number(p.PressureAngleDegrees, nameof(p.PressureAngleDegrees)) ?? 30,
            Number(p.Addendum, nameof(p.Addendum)) ?? .5, Number(p.Dedendum, nameof(p.Dedendum)) ?? .85,
            Number(p.ProfileShift, nameof(p.ProfileShift)) ?? 0, Number(p.RootFillet, nameof(p.RootFillet)) ?? .4,
            Number(p.Thinning, nameof(p.Thinning)) ?? 0);
        var fit = new InvoluteHubFit(RequiredNumber(p.SideClearance, nameof(p.SideClearance), "mm total on the pitch circle"),
            Number(p.HubAddendum, nameof(p.HubAddendum)) ?? .5, RequiredNumber(p.TipClearance, nameof(p.TipClearance), "mm"),
            Number(p.HubRootRound, nameof(p.HubRootRound)) ?? 0, Number(p.FormClearance, nameof(p.FormClearance)) ?? 0);
        if (!shaft.TryGetGeometry(out var cut, out var shaftRefusal))
            throw WrapInvoluteShaft(shaft, shaftRefusal);

        var within = Math.Clamp(module * 5e-4, 1e-6, 1e-2);
        var sourceTolerance = within * ToothOutlineFitting.SourceShare;
        try
        {
            var initialShaft = cut.CreateOutline(sourceTolerance);
            if (!fit.TryCreateHub(shaft, cut, out var hub, out var hubFailure))
                throw WrapInvoluteFit(fit, hubFailure);
            var initialHub = hub.CreateOutline(sourceTolerance);
            var pair = PairOf(initialShaft.FitSplines(within).Outline, initialHub.FitSplines(within).Outline);
            var made = new ShaftSplineDimensions
            {
                ToothCount = p.ToothCount, AssemblyPositions = p.ToothCount,
                ShaftMajorDiameter = 2 * cut.TipRadius, ShaftMinorDiameter = 2 * cut.RootRadius,
                HubMajorDiameter = 2 * hub.MajorRadius, HubMinorDiameter = 2 * hub.MinorRadius,
                PitchDiameter = 2 * cut.PitchRadius, BaseDiameter = 2 * cut.BaseRadius, FormDiameter = 2 * cut.FormRadius,
                IsUndercut = cut.IsUndercut, SideClearanceEach = fit.SideClearance / 2,
                TipGap = hub.MajorRadius - cut.TipRadius, RootGap = hub.MinorRadius - cut.RootRadius, FormGap = hub.MinorRadius - cut.FormRadius,
                TurningPlayDegrees = double.RadiansToDegrees(fit.SideClearance / (2 * cut.PitchRadius)), FlankTolerance = within,
            };
            return (pair, made);
        }
        catch (ToothOutlineException error)
        {
            throw WrapOutline(error);
        }
        catch (ToothFitException error)
        {
            var reason = error.Reason == ToothFitRefusal.DistanceUnproved ? GeometryUnproved : InvalidGeometry;
            throw new ShaftSplinePlanException(reason, value: error.ReachedBound, detail: error.Reason.ToString(), inner: error);
        }
    }

    private static (ToothPair Pair, ShaftSplineDimensions Dimensions) CreateStraightPair(ShaftSplineParameters p)
    {
        var major = RequiredNumber(p.MajorDiameter, nameof(p.MajorDiameter), "mm");
        var minor = RequiredNumber(p.MinorDiameter, nameof(p.MinorDiameter), "mm");
        var root = Number(p.RootRound, nameof(p.RootRound)) ?? 0;
        var tip = p.TipTreatment switch
        {
            ToothTipFinish.Treatment.Plain => ToothTipFinish.Plain,
            ToothTipFinish.Treatment.Chamfer => ToothTipFinish.Chamfer(RequiredNumber(p.TipSize, nameof(p.TipSize), "mm down the flank")),
            ToothTipFinish.Treatment.Round => ToothTipFinish.Round(RequiredNumber(p.TipSize, nameof(p.TipSize), "mm round radius")),
            _ => throw new ArgumentOutOfRangeException(nameof(p.TipTreatment)),
        };
        var fit = new StraightToothHubFit(RequiredNumber(p.SideClearance, nameof(p.SideClearance), "mm each side perpendicular to the flank"),
            RequiredNumber(p.MajorClearance, nameof(p.MajorClearance), "mm"), RequiredNumber(p.MinorClearance, nameof(p.MinorClearance), "mm"),
            Number(p.HubRootRound, nameof(p.HubRootRound)) ?? 0, Number(p.HubTipRound, nameof(p.HubTipRound)) ?? 0);
        var tolerance = Math.Clamp(Math.Abs(major - minor) * 5e-4, 1e-6, 1);
        var serrated = p.Form == ShaftSplineForm.Serration;
        StraightToothProfile shaft;
        ToothOutline shaftOutline;
        double? sharpTip = null;
        try
        {
            if (serrated)
            {
                var input = new SerrationShaftProfile(p.ToothCount, major, minor, Number(p.FlankAngleDegrees, nameof(p.FlankAngleDegrees)) ?? 90, tip, root);
                shaft = input.GetProfile();
                shaftOutline = shaft.CreateOutline(tolerance);
                try { sharpTip = 2 * input.GetSharpTipRadius(); }
                catch (StraightToothException error) when (error.Reason is StraightToothRefusal.FlanksParallel or StraightToothRefusal.SharpTipTooFar) { }
            }
            else
            {
                var input = new StraightSplineShaftProfile(p.ToothCount, major, minor, RequiredNumber(p.ToothWidth, nameof(p.ToothWidth), "mm"), root, tip);
                shaft = input.GetProfile();
                shaftOutline = shaft.CreateOutline(tolerance);
            }
        }
        catch (ArgumentOutOfRangeException error) { throw WrapStraightNumber(error, p); }
        catch (StraightToothException error) { throw WrapStraightGeometry(error, isHub: false, serrated); }
        catch (ToothOutlineException error) { throw WrapOutline(error); }

        try
        {
            var hub = fit.GetHubProfile(shaft);
            var pair = PairOf(shaftOutline, hub.CreateOutline(tolerance));
            var made = new ShaftSplineDimensions
            {
                ToothCount = p.ToothCount, AssemblyPositions = p.ToothCount, SharpTipDiameter = sharpTip,
                ShaftMajorDiameter = major, ShaftMinorDiameter = minor,
                HubMajorDiameter = 2 * hub.Major, HubMinorDiameter = 2 * hub.Minor,
                SideClearanceEach = fit.SideClearance, TipGap = hub.Major - major / 2, RootGap = hub.Minor - minor / 2,
                TurningPlayDegrees = double.RadiansToDegrees(fit.MeasureTurningPlay(shaft)),
            };
            return (pair, made);
        }
        catch (ArgumentOutOfRangeException error) { throw WrapStraightNumber(error, p); }
        catch (StraightToothException error) { throw WrapStraightGeometry(error, isHub: true, serrated); }
        catch (ToothOutlineException error) { throw WrapOutline(error); }
    }

    private static ShaftSplinePlanException WrapInvoluteShaft(InvoluteShaftProfile shaft, InvoluteShaftRefusal reason)
    {
        const double most = ToothOutline.MaximumLength;
        return reason switch
        {
            InvoluteShaftRefusal.Module => Range(nameof(ShaftSplineParameters.Module), shaft.Module, 0, 1000),
            InvoluteShaftRefusal.ToothCount => Range(nameof(ShaftSplineParameters.ToothCount), shaft.ToothCount, 2, ToothOutline.MaximumTeeth),
            InvoluteShaftRefusal.PressureAngle => Range(nameof(ShaftSplineParameters.PressureAngleDegrees), shaft.PressureAngleDegrees, 1, 50),
            InvoluteShaftRefusal.Addendum => Range(nameof(ShaftSplineParameters.Addendum), shaft.Addendum, 0, 5),
            InvoluteShaftRefusal.Dedendum => Range(nameof(ShaftSplineParameters.Dedendum), shaft.Dedendum, 0, 5),
            InvoluteShaftRefusal.Shift => Range(nameof(ShaftSplineParameters.ProfileShift), shaft.Shift, -5, 5),
            InvoluteShaftRefusal.ToolTipRadius => Range(nameof(ShaftSplineParameters.RootFillet), shaft.ToolTipRadius, 0, 5),
            InvoluteShaftRefusal.Thinning => Range(nameof(ShaftSplineParameters.Thinning), shaft.Thinning, -most, most),
            InvoluteShaftRefusal.ToothThickness => Geometry(nameof(ShaftSplineParameters.Thinning)),
            InvoluteShaftRefusal.RootInsideAxis => Geometry(nameof(ShaftSplineParameters.Dedendum)),
            InvoluteShaftRefusal.RootAboveTipRound or InvoluteShaftRefusal.TipRoundsOverlap or InvoluteShaftRefusal.FilletMissesFlank or
                InvoluteShaftRefusal.FilletsCross => Geometry(nameof(ShaftSplineParameters.RootFillet)),
            InvoluteShaftRefusal.CutThrough => Geometry(nameof(ShaftSplineParameters.ProfileShift)),
            InvoluteShaftRefusal.SeparationUnproved => new(GeometryUnproved, nameof(ShaftSplineParameters.RootFillet), detail: reason.ToString()),
            InvoluteShaftRefusal.NoFlankLeft or InvoluteShaftRefusal.PointedBelowTip => Geometry(nameof(ShaftSplineParameters.Addendum)),
            _ => Geometry(null),
        };

        ShaftSplinePlanException Geometry(string? name) => new(InvalidGeometry, name, detail: reason.ToString());
    }

    private static ShaftSplinePlanException WrapInvoluteFit(InvoluteHubFit fit, InvoluteFitFailure failure)
    {
        const double most = ToothOutline.MaximumLength;
        return failure.Reason switch
        {
            InvoluteFitRefusal.SideClearance => Range(nameof(ShaftSplineParameters.SideClearance), fit.SideClearance, 0, most),
            InvoluteFitRefusal.HubAddendum => Range(nameof(ShaftSplineParameters.HubAddendum), fit.HubAddendum, 0, 5),
            InvoluteFitRefusal.TipClearance => Range(nameof(ShaftSplineParameters.TipClearance), fit.TipClearance, 0, most),
            InvoluteFitRefusal.FormClearance => Range(nameof(ShaftSplineParameters.FormClearance), fit.FormClearance, 0, most),
            InvoluteFitRefusal.HubReachesFillet => new(InvalidGeometry, nameof(ShaftSplineParameters.HubAddendum), detail: failure.Reason.ToString()),
            InvoluteFitRefusal.HubRoundsReachTips => new(InvalidGeometry, nameof(ShaftSplineParameters.HubRootRound), detail: failure.Reason.ToString()),
            InvoluteFitRefusal.HubGeometry => WrapHubGeometry(fit, failure.HubRefusal),
            _ => new(InvalidGeometry, detail: failure.Reason.ToString()),
        };
    }

    private static ShaftSplinePlanException WrapHubGeometry(InvoluteHubFit fit, InvoluteHubRefusal reason) => reason switch
    {
        InvoluteHubRefusal.FilletRadius => Range(nameof(ShaftSplineParameters.HubRootRound), fit.HubFilletRadius, 0, ToothOutline.MaximumLength),
        InvoluteHubRefusal.SpaceWidth or InvoluteHubRefusal.SpacesAsWideAsPitch or InvoluteHubRefusal.SpacesMeetAtTips =>
            new(InvalidGeometry, nameof(ShaftSplineParameters.SideClearance), detail: reason.ToString()),
        InvoluteHubRefusal.MinorRadius or InvoluteHubRefusal.TipsBelowBase =>
            new(InvalidGeometry, nameof(ShaftSplineParameters.HubAddendum), detail: reason.ToString()),
        InvoluteHubRefusal.MajorRadius => new(InvalidGeometry, nameof(ShaftSplineParameters.TipClearance), detail: reason.ToString()),
        InvoluteHubRefusal.RootsInsideRound or InvoluteHubRefusal.RootRoundsOverlap =>
            new(InvalidGeometry, nameof(ShaftSplineParameters.HubRootRound), detail: reason.ToString()),
        _ => new(InvalidGeometry, detail: reason.ToString()),
    };

    private static ShaftSplinePlanException WrapStraightNumber(ArgumentOutOfRangeException error, ShaftSplineParameters input)
    {
        (string? Name, double Minimum, double Maximum) range = error.ParamName switch
        {
            "toothCount" => (nameof(ShaftSplineParameters.ToothCount), 1d, ToothOutline.MaximumTeeth),
            "majorDiameter" => (nameof(ShaftSplineParameters.MajorDiameter), 0, ToothOutline.MaximumLength),
            "minorDiameter" => (nameof(ShaftSplineParameters.MinorDiameter), 0, ToothOutline.MaximumLength),
            nameof(SerrationShaftProfile.FlankAngleDegrees) => (nameof(ShaftSplineParameters.FlankAngleDegrees), 0, 170),
            nameof(ToothTipFinish.Size) => (nameof(ShaftSplineParameters.TipSize), 0, ToothOutline.MaximumLength),
            nameof(StraightSplineShaftProfile.RootRoundRadius) => (nameof(ShaftSplineParameters.RootRound), 0, ToothOutline.MaximumLength),
            nameof(StraightToothHubFit.HubRootRoundRadius) => (nameof(ShaftSplineParameters.HubRootRound), 0, ToothOutline.MaximumLength),
            nameof(StraightToothHubFit.HubTipRoundRadius) => (nameof(ShaftSplineParameters.HubTipRound), 0, ToothOutline.MaximumLength),
            _ => (error.ParamName, 0, ToothOutline.MaximumLength),
        };
        var (name, minimum, maximum) = range;
        var value = error.ActualValue switch
        {
            double number => number,
            int count => (double)count,
            _ when name == nameof(input.ToothCount) => input.ToothCount,
            _ when name == nameof(input.FlankAngleDegrees) => input.FlankAngleDegrees,
            _ => (double?)null,
        };
        return new(OutOfRange, name, value, minimum, maximum, inner: error);
    }

    private static ShaftSplinePlanException WrapStraightGeometry(StraightToothException error, bool isHub, bool serrated)
    {
        var side = nameof(ShaftSplineParameters.SideClearance);
        var flank = serrated ? nameof(ShaftSplineParameters.FlankAngleDegrees) : nameof(ShaftSplineParameters.ToothWidth);
        var minor = nameof(ShaftSplineParameters.MinorDiameter);
        var tip = nameof(ShaftSplineParameters.TipSize);
        var name = error.Reason switch
        {
            StraightToothRefusal.MinorNotSmaller => minor,
            StraightToothRefusal.FlankMissesCircles or StraightToothRefusal.TeethMeetAtRoot => isHub ? side : flank,
            StraightToothRefusal.ChamferTooLarge or StraightToothRefusal.TipCornersMeet => tip,
            StraightToothRefusal.MajorRoundTooLarge or StraightToothRefusal.NoStraightFlank => isHub ? nameof(ShaftSplineParameters.HubRootRound) : tip,
            StraightToothRefusal.MinorRoundTooLarge => isHub ? nameof(ShaftSplineParameters.HubTipRound) : nameof(ShaftSplineParameters.RootRound),
            StraightToothRefusal.HubRootRoundsMeet or StraightToothRefusal.HubRootRoundsTooClose => nameof(ShaftSplineParameters.HubRootRound),
            StraightToothRefusal.HubTeethTooNarrow or StraightToothRefusal.TurnsFreely => side,
            StraightToothRefusal.MinorClearanceTooLarge => nameof(ShaftSplineParameters.MinorClearance),
            StraightToothRefusal.HubTipsTooClose => nameof(ShaftSplineParameters.HubTipRound),
            _ => null,
        };
        return new(InvalidGeometry, name, detail: error.Reason.ToString(), inner: error);
    }

    private static ShaftSplinePlanException WrapOutline(ToothOutlineException error)
    {
        var reason = error.Reason is ToothOutlineRefusal.ChordUnproved or ToothOutlineRefusal.CrossingCheckTooIntricate
            ? GeometryUnproved : InvalidGeometry;
        return new(reason, value: error.ReachedBound, detail: error.Reason.ToString(), inner: error);
    }

    private static ShaftSplinePlanException Range(string parameter, double value, double minimum, double maximum) =>
        new(OutOfRange, parameter, value, minimum, maximum);
}
