using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSignedToroidalSurfaceReplicaTests
{
    /// <summary>Preserves the signed or zero major radius and explicit selector on the transformed angular chart.</summary>
    [Test]
    [Arguments(50UL, 1d, -1)]
    [Arguments(51UL, 2d, -1)]
    [Arguments(52UL, -1d, -1)]
    [Arguments(53UL, 1d, 1)]
    [Arguments(54UL, 1d, 0)]
    [Arguments(55UL, 0d, -1)]
    public async Task Should_move_the_signed_toroidal_chart_without_retiming(ulong parentId, double parentMajor, int selector)
    {
        var reader = Read($"#900=SURFACE_REPLICA('',#{parentId},#21);");
        var replica = (ToroidalSurface3d)reader.ReadSurface(900);
        bool? selectOuter = selector < 0 ? null : selector == 1;
        await Assert.That(replica.MajorRadius).IsEqualTo(2 * parentMajor);
        await Assert.That(replica.MinorRadius).IsEqualTo(4d);
        await Assert.That(replica.SelectOuter).IsEqualTo(selectOuter);

        // The saved SolidCore rows describe the original parent and operator #21.
        // The appended replica's expected points are the captured operator applied to the captured parent samples.
        var native = await SolidCoreReference.ReadObservations("step_instances", "TEDTOOLKIT_STEP_INSTANCES_SOLIDCORE_REFERENCE");
        var samples = native[$"surface-{parentId}"];
        var transform = native["transform-21"];
        for (var sample = 0; sample < samples.Length; sample += 5)
        {
            var u = samples[sample];
            var v = samples[sample + 1];
            var x = samples[sample + 2];
            var y = samples[sample + 3];
            var z = samples[sample + 4];
            Point3d moved = new(
                transform[0] + transform[3] * x + transform[6] * y + transform[9] * z,
                transform[1] + transform[4] * x + transform[7] * y + transform[10] * z,
                transform[2] + transform[5] * x + transform[8] * y + transform[11] * z);
            await Assert.That(replica.Evaluate(u, v).OffsetFrom(moved).Length).IsLessThan(1e-11);
        }
        await AssertJet(replica, 2 * parentMajor, 4, .37, 1.2);
        await AssertJet(replica, 2 * parentMajor, 4, .6, Math.PI);
    }

    /// <summary>Keeps the ordinary ring carrier and honors a branch hint even when both radii describe a ring.</summary>
    [Test]
    public async Task Should_distinguish_a_ring_record_from_a_branch_hinted_torus()
    {
        var reader = Read("""
            #900=SURFACE_REPLICA('',#58,#21);
            #901=DEGENERATE_TOROIDAL_SURFACE('',#5,5.,2.,.T.);
            #902=SURFACE_REPLICA('',#901,#21);
            """);
        var ring = (TorusSurface3d)reader.ReadSurface(900);
        var hinted = (ToroidalSurface3d)reader.ReadSurface(902);
        await Assert.That((ring.MajorRadius, ring.MinorRadius)).IsEqualTo((10d, 4d));
        await Assert.That((hinted.MajorRadius, hinted.MinorRadius)).IsEqualTo((10d, 4d));
        await Assert.That(hinted.SelectOuter is true).IsTrue();
        await AssertJet(ring, 10, 4, .37, 1.2);
        await AssertJet(hinted, 10, 4, .37, 1.2);
    }

    /// <summary>Keeps degree-authored trims angular on both axes in an inch-based model.</summary>
    [Test]
    public async Task Should_convert_both_pcurve_axes_and_rectangles_to_radians()
    {
        var reader = Read("""
            #900=SURFACE_REPLICA('',#53,#21);
            #901=PCURVE('',#900,#84);
            #902=RECTANGULAR_TRIMMED_SURFACE('',#900,0.,90.,180.,270.,.T.,.T.);
            #903=PCURVE('',#902,#84);
            """, contextId: 120);
        var surface = (ToroidalSurface3d)reader.ReadSurface(900);
        var rectangle = (StepRectangularTrimmedSurface)reader.ReadSurface(902);
        var originalChart = reader.ReadParameterCurve(901);
        var trimmedChart = reader.ReadParameterCurve(903);
        await Assert.That(surface.MajorRadius).IsEqualTo(50.8).Within(1e-12);
        await Assert.That(surface.MinorRadius).IsEqualTo(101.6).Within(1e-12);
        await Assert.That(ReferenceEquals(rectangle.Basis, surface)).IsTrue();
        await Assert.That(ReferenceEquals(originalChart.Surface, surface)).IsTrue();
        await Assert.That(ReferenceEquals(trimmedChart.Surface, rectangle)).IsTrue();
        await Assert.That(rectangle.FirstCorner.X).IsEqualTo(0d);
        await Assert.That(rectangle.FirstCorner.Y).IsEqualTo(Math.PI).Within(1e-12);
        await Assert.That(rectangle.SecondCorner.X).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(rectangle.SecondCorner.Y).IsEqualTo(3 * Math.PI / 2).Within(1e-12);

        var diagonal = 50.8 / Math.Sqrt(2);
        Point3d expected = new(127 + diagonal, -diagonal, 0);
        foreach (var pcurve in new[] { originalChart, trimmedChart })
        {
            var uv = pcurve.Evaluate(.5);
            await Assert.That(uv.X).IsEqualTo(Math.PI / 4).Within(1e-12);
            await Assert.That(uv.Y).IsEqualTo(Math.PI).Within(1e-12);
            await Assert.That(pcurve.EvaluateOnSurface(.5).OffsetFrom(expected).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Applies the same proper placement rule to signed and branch-hinted parents.</summary>
    [Test]
    [Arguments(52UL)]
    [Arguments(54UL)]
    public async Task Should_refuse_reflected_placement(ulong parentId)
    {
        var reader = Read($"#900=SURFACE_REPLICA('',#{parentId},#22);");
        await Assert.That(() => reader.ReadSurface(900)).Throws<NotSupportedException>().WithMessageMatching("*mirrors*");
    }

    /// <summary>Distinguishes exactly zero from underflow and keeps distinct radii away from the horn boundary.</summary>
    [Test]
    public async Task Should_keep_an_authored_zero_and_refuse_a_rounded_radius_transition()
    {
        var reader = Read("""
            #900=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,$,#1,4.9406564584124654E-324,$);
            #901=TOROIDAL_SURFACE('',#5,-.25,2.);
            #902=DEGENERATE_TOROIDAL_SURFACE('',#5,-1.,1.25,.F.);
            #903=SURFACE_REPLICA('',#55,#900);
            #904=SURFACE_REPLICA('',#901,#900);
            #905=SURFACE_REPLICA('',#902,#900);
            """);
        var zero = (ToroidalSurface3d)reader.ReadSurface(903);
        await Assert.That((zero.MajorRadius, zero.MinorRadius)).IsEqualTo((0d, 2 * double.Epsilon));
        await Assert.That(() => reader.ReadSurface(904)).Throws<StepGeometryException>().WithMessageMatching("*signed major radius*");
        await Assert.That(() => reader.ReadSurface(905)).Throws<StepGeometryException>().WithMessageMatching("*relation between its radii*");
    }

    private static async Task AssertJet(ISurface3d surface, double major, double tube, double u, double v)
    {
        var (sinU, cosU) = Math.SinCos(u);
        var (sinV, cosV) = Math.SinCos(v);
        var radial = major + tube * cosV;
        // The fixture operator sends X to +Y and Y to -X, and moves the center to (5, 0, 0).
        Point3d point = new(5 - radial * sinU, radial * cosU, tube * sinV);
        Vector3d du = new(-radial * cosU, -radial * sinU, 0);
        Vector3d dv = new(tube * sinV * sinU, -tube * sinV * cosU, tube * cosV);
        var measured = surface.EvaluateWithDerivatives(u, v);
        await Assert.That(measured.Point.OffsetFrom(point).Length).IsLessThan(1e-11);
        await Assert.That(measured.DerivativeU.Subtract(du).Length).IsLessThan(1e-11);
        await Assert.That(measured.DerivativeV.Subtract(dv).Length).IsLessThan(1e-11);
    }

    private static StepGeometryReader Read(string addedEntities, ulong? contextId = null)
    {
        var fixture = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_instances.stp"));
        var endOfData = fixture.LastIndexOf("\nENDSEC;", StringComparison.Ordinal);
        if (endOfData < 0)
            throw new InvalidDataException("The STEP instance fixture must end with a DATA section.");

        var augmented = fixture.Insert(endOfData + 1, addedEntities + "\n");
        return new(StepPart21.Parse(augmented), contextId);
    }
}
