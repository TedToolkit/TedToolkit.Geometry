// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the quantities, units and plain-number examples of solidcore/src/error/teeth.rs.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal sealed class ShaftSplineRefusalWordsTests
{
    [Test]
    public async Task Plan_errors_should_name_the_dimension_and_the_corrective_limit()
    {
        var source = new ShaftSplineParameters { Form = ShaftSplineForm.Involute, ToothCount = 20, Length = 20,
            Module = 1.5, SideClearance = .06, TipClearance = .2 };
        (ShaftSplineParameters Input, string Text)[] cases =
        [
            (source with { Length = double.NaN }, "the splined length must be a number"),
            (source with { Length = -1e-9 }, "the splined length must be from 0.001 to 100000 mm, not -1e-9"),
            (source with { Length = -0.0 }, "the splined length must be from 0.001 to 100000 mm, not 0"),
            (source with { Length = -.5123456789 }, "the splined length must be from 0.001 to 100000 mm, not -0.512346"),
            (source with { Module = null }, "the module is required (mm)"),
            (source with { SideClearance = null }, "the side clearance is required (mm, both sides together on the pitch circle)"),
            (source with { HubDiameter = 22 }, "the hub's outside diameter is for a hub that is made: give it only when a hub is made"),
            (source with { Target = ShaftSplineTarget.Both }, "the hub's outside diameter is required to make the hub (mm)"),
            (source with { MasterAngleDegrees = 2 }, "the master spline's angle is where the master spline sits: give it only with a master spline"),
            (source with { Master = MasterSplineForm.WideTooth, MasterAngleDegrees = 400 }, "the master spline's angle must be from -360 to 360 (degrees), not 400"),
            (source with { EndChamfer = new(-1) }, "the end chamfer must be from 0 to 100000 mm, not -1"),
            (source with { EntryChamfer = new(AngleDegrees: 35) }, "the entry chamfer's angle shapes the entry chamfer: give it only with the entry chamfer"),
            (source with { EndChamfer = new(.5, .2, 35) }, "the end chamfer's second distance and the end chamfer's angle both set how far the end chamfer reaches across the end: give one of them, not both"),
            (source with { EndChamfer = new(.5, double.NaN) }, "the end chamfer's second distance must be a number of more than 0 and at most 100000 mm"),
            (source with { EntryChamfer = new(.5, AngleDegrees: 90) }, "the entry chamfer's angle must be more than 0 and less than 90 (degrees), not 90"),
            (source with { PressureAngleDegrees = 65 }, "the pressure angle must be at most 50, not 65"),
        ];
        var culture = CultureInfo.CurrentCulture;
        try
        {
            CultureInfo.CurrentCulture = CultureInfo.GetCultureInfo("de-DE");
            foreach (var (input, expected) in cases)
            {
                var failure = await Assert.That(() => ShaftSplinePlanner.CreatePlan(input)).Throws<ShaftSplinePlanException>();
                await Assert.That(failure!.Message).IsEqualTo(expected);
            }
        }
        finally
        {
            CultureInfo.CurrentCulture = culture;
        }
    }

    [Test]
    public async Task Cutter_refusals_keep_the_original_numeric_payload_and_name_the_radial_reach()
    {
        var invalid = await Assert.That(() => ShaftSplinePlanner.GetCutterRadius(double.NaN, 1, 3.5, .1)).Throws<ShaftSplinePlanException>();
        await Assert.That(invalid!.Message).IsEqualTo("the cutter's diameter must be a number of at most 100000 mm");
        await Assert.That(invalid.Maximum).IsEqualTo((double?)100000);
        var small = await Assert.That(() => ShaftSplinePlanner.GetCutterRadius(4, 1, 3.5, .1)).Throws<ShaftSplinePlanException>();
        await Assert.That(small!.Message).IsEqualTo("the cutter's diameter must be more than 5.2 mm: the cutter's radius must reach past the depth of the teeth");
        await Assert.That(small.Minimum).IsEqualTo((double?)5.2);
        await Assert.That(small.ParameterName).IsEqualTo(nameof(ShaftSplineParameters.CutterDiameter));
        await Assert.That(ShaftSplinePlanner.GetCutterRadius(6, 1, 3.5, .1)).IsEqualTo(3d);
    }
}
