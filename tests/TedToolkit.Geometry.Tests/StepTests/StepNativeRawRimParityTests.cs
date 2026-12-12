// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes SmlibImportTrims and SolidCore's late STEP trim repair at the repository pin.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepNativeRawRimParityTests
{
    [Test]
    [Arguments("step_tangent_coil_wire_scale0_998.stp", 3.141624256363258, 9.045660085156866,
        3.0927582537899623, 9.095891106397824, -0.8081976886106608, 6.770653107621555, 12.066414745834733)]
    [Arguments("step_tangent_coil_wire_scale1.stp", 3.125275209785003, 9.04566036902792,
        3.109011991468018, 9.095891285601269, -0.8081229034541852, 6.770658335997539, 12.066414746546247)]
    [Arguments("step_tangent_coil_wire_scale1_002.stp", 3.12523888340051, 9.045660716264829,
        3.109033515857146, 9.095891464787975, -0.8080483235771032, 6.770663563545848, 12.066401668788433)]
    public async Task Should_import_the_spatial_rims_with_the_native_cubic_clock_and_tangents(string fixture,
        double firstHandleU, double firstHandleV, double secondHandleU, double secondHandleV,
        double retrackedControlU, double retrackedControlV, double wallEndV)
    {
        // SolidCore p1.rs::fix_boundary_tangents sees a different U tolerance in these imports.
        // The source STEP edges retain their own parameter clocks through the whole-drop route.
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", fixture);
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(File.ReadAllText(path)));
        await Assert.That(result.Failures).IsEmpty();
        var body = result.Bodies.Single();
        body.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = body.Record.Faces[body.FaceOrigins.IndexOf(343UL)];
        var loop = body.Record.Loops[wall.Loops.Single()];
        var domain = wall.ModeledDomain!.Value;
        await Assert.That(domain.VEnd).IsEqualTo(wallEndV).Within(1e-8);

        var nearRim = ReadRim(-Math.PI, -.5 * Math.PI);
        await Assert.That(nearRim.Degree).IsEqualTo(3);
        await Assert.That(nearRim.Controls.Length).IsEqualTo(79);
        await Assert.That(nearRim.Knots[4]).IsEqualTo(-Math.PI + Math.PI / 64).Within(1e-12);
        var hasShortSeamSpan = fixture == "step_tangent_coil_wire_scale1.stp";
        // The 1.62e-6 U knot span amplifies a one-ULP change in the starting V when
        // evaluating the offset tangent. The narrow-span case also checks the 3D lift.
        await Assert.That(nearRim.Controls[1].X).IsEqualTo(firstHandleU).Within(hasShortSeamSpan ? 4e-7 : 1e-9);
        await Assert.That(nearRim.Controls[1].Y).IsEqualTo(firstHandleV).Within(1e-9);
        await Assert.That(nearRim.Controls[2].X).IsEqualTo(secondHandleU).Within(1e-9);
        await Assert.That(nearRim.Controls[2].Y).IsEqualTo(secondHandleV).Within(1e-9);
        if (hasShortSeamSpan)
        {
            await Assert.That(domain.UStart).IsEqualTo(-3.141591034993544);
            await AssertShortSpanLift(wall.Surface!, nearRim);
        }

        // tracked.rs::followed keeps doubled interior knots in the repair of the long cut rim.
        var retracked = ReadRim(-.5 * Math.PI, Math.PI);
        await Assert.That(retracked.Degree).IsEqualTo(3);
        await Assert.That(retracked.Controls.Length).IsEqualTo(130);
        await Assert.That(retracked.Knots[4]).IsEqualTo(-1.497165248976386).Within(1e-12);
        await Assert.That(retracked.Knots[4]).IsEqualTo(retracked.Knots[5]);
        await Assert.That(retracked.Knots[6]).IsEqualTo(-1.4235341711578746).Within(1e-12);
        await Assert.That(retracked.Controls[65].X).IsEqualTo(retrackedControlU).Within(1e-8);
        await Assert.That(retracked.Controls[65].Y).IsEqualTo(retrackedControlV).Within(1e-8);

        foreach (var start in new[] { 0, 2 })
        {
            var rim = ReadRim(start, start + 2);
            await Assert.That(rim.Degree).IsEqualTo(3);
            await Assert.That(rim.Controls.Length).IsEqualTo(49);
            for (var i = 1; i < 16; i++)
                await Assert.That(rim.Knots[3 * i + 1]).IsEqualTo(start + i / 8d).Within(1e-12);
        }

        SplineCurve2dRecord ReadRim(double start, double end)
        {
            var use = loop.Trims.Single(use => use.Edge is { } index &&
                body.Record.Edges[index].Start == start && body.Record.Edges[index].End == end);
            return (SplineCurve2dRecord)use.ParameterCurve!;
        }
    }

    private static async Task AssertShortSpanLift(SplineSurfaceRecord carrier, SplineCurve2dRecord rim)
    {
        // These sites lift the first cubic leaf using the pinned STEP provider's final surface and trim.
        Point3d[] expected =
        [
            new(-6.3182338995287335, 2.892411870337075, 1.61062372765717),
            new(-6.371794198657071, 2.7728581846185065, 1.6106211235820918),
            new(-6.423105190045804, 2.6523467202970683, 1.6106218340352667),
            new(-6.472141893244317, 2.530917428016833, 1.6106257451930928),
            new(-6.5188793689931686, 2.4086102567150895, 1.6106327429688587),
            new(-6.5632927459678925, 2.285465161768099, 1.6106427130722087),
            new(-6.605357223057893, 2.161522101928875, 1.610655541068333),
            new(-6.645048071626999, 2.036821036248858, 1.6106711124369761),
            new(-6.682340847394387, 1.9114019825177173, 1.6106893126312702),
        ];
        var surface = SurfaceConverter.ToKernel(carrier);
        var curve = UvCurveConverter.ToKernel(rim);
        for (var i = 0; i < expected.Length; i++)
        {
            var parameter = double.Lerp(rim.Knots[0], rim.Knots[4], (double)i / (expected.Length - 1));
            var uv = curve.Evaluate(parameter);
            await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(expected[i]).Length).IsLessThan(1e-7);
        }
    }
}
