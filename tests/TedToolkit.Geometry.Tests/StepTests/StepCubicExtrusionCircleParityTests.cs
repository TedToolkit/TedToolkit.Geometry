// Adapted from solidcore-step/src/topology_tests.rs, spline_circle. See NOTICE.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepCubicExtrusionCircleParityTests
{
    [Test]
    public async Task Should_label_the_extrusion_of_an_exact_rational_cubic_as_a_cylinder()
    {
        // Elevate each quadratic quarter of #587 in homogeneous coordinates.
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp"));
        var start = source.IndexOf("#587=", StringComparison.Ordinal);
        var end = source.IndexOf("#588=", StringComparison.Ordinal);
        const string cubic = """
            #20001=CARTESIAN_POINT('',(6.,4.928932188134525,0.));
            #20002=CARTESIAN_POINT('',(3.928932188134525,7.,0.));
            #20003=CARTESIAN_POINT('',(-1.928932188134525,7.,0.));
            #20004=CARTESIAN_POINT('',(-4.,4.928932188134525,0.));
            #20005=CARTESIAN_POINT('',(-4.,-0.928932188134525,0.));
            #20006=CARTESIAN_POINT('',(-1.928932188134525,-3.,0.));
            #20007=CARTESIAN_POINT('',(3.928932188134525,-3.,0.));
            #20008=CARTESIAN_POINT('',(6.,-0.928932188134525,0.));
            #587=(BOUNDED_CURVE() B_SPLINE_CURVE(3,(#406,#20001,#20002,#581,#20003,#20004,#583,#20005,#20006,#585,#20007,#20008,#406),.UNSPECIFIED.,.T.,.F.)
              B_SPLINE_CURVE_WITH_KNOTS((4,3,3,3,4),(0.,1.,2.,3.,4.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM()
              RATIONAL_B_SPLINE_CURVE((1.,0.804737854124365,0.804737854124365,1.,0.804737854124365,0.804737854124365,
                1.,0.804737854124365,0.804737854124365,1.,0.804737854124365,0.804737854124365,1.))
              REPRESENTATION_ITEM(''));
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(source[..start] + cubic + source[end..]));
        var profile = (BSplineCurve)((LinearExtrusionSurface3d)reader.ReadSurface(588)).Profile;
        await Assert.That(profile.Degree).IsEqualTo(3);
        var solid = reader.ReadSolid(591);
        var cylinder = (CylinderSurfaceRecord)solid.Faces.Single(f => f.SurfaceLabel is CylinderSurfaceRecord).SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(5d).Within(1e-12);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(50000d)]
    public async Task Should_refuse_the_straight_seam_and_keep_a_quarter_arc_at_the_same_translation(double shift)
    {
        var seam = new BSplineCurve(3, [
            new(shift + 681.260037996487, 187.44692670357483, 52.85495796514432),
            new(shift + 680.9158873817419, 191.38065431391036, 54.27139725475507),
            new(shift + 680.2537941324069, 198.9485961621376, 56.9964316584237),
            new(shift + 679.3160225935635, 209.66758248669714, 60.856078497380125),
            new(shift + 678.5127273075279, 218.84917330359616, 64.16212726839862),
            new(shift + 677.8622207424097, 226.28433846458321, 66.83933124789313),
            new(shift + 677.4874017361843, 230.568439785698, 68.3819177764027),
            new(shift + 677.3222395706246, 232.45620871116463, 69.06165148653872),
        ],
        [3.0, 3.0, 3.0, 3.0, 3.262194489040001, 3.5044250097276883, 3.7144522474345854, 3.8741747496344305, 4.0, 4.0, 4.0, 4.0],
        [1.0, 1.0, 1.0000000000000002, 0.9999999999999993, 1.0000000000000002, 0.9999999999999998, 1.0, 1.0]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(seam, out _)).IsFalse();

        var arc = Quarter(shift);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(arc, out var circle)).IsTrue();
        await Assert.That(circle.Radius).IsEqualTo(500d).Within(5e-7);
        await Assert.That(circle.Center.OffsetFrom(new(700 + shift, 200, 50)).Length).IsLessThanOrEqualTo(5e-7);
    }

    [Test]
    public async Task Should_refuse_the_huge_radius_of_a_straight_edge_but_accept_a_short_arc()
    {
        var edge = new BSplineCurve(3, [
            new(16.133668494811765, 9.5, 4.030554845216747),
            new(16.139917155358653, 9.5, 3.998557674207527),
            new(16.152412811677777, 9.5, 3.93457083163494),
            new(16.17115594164661, 9.5, 3.8385932073155997),
            new(16.18989959508731, 9.5, 3.742612681612636),
            new(16.214890770645724, 9.5, 3.6146405817892404),
            new(16.3648384186678, 9.499999999999998, 2.8468048370734045),
            new(16.521034038738428, 9.5, 2.04697515073184),
            new(16.677229505962494, 9.5, 1.2471462484944809),
            new(16.70846881885804, 9.5, 1.0871794216147013),
            new(16.733459628692405, 9.5, 0.9592089735993286),
            new(16.74595542658399, 9.5, 0.8952222206177156),
            new(16.75220388779743, 9.5, 0.8632255139657978),
        ],
        [1.0, 1.0, 1.0, 1.0, 1.0303031031089829, 1.0606061639094815, 1.0909091782520413, 1.1212122050429691, 1.1818182528475165, 1.8181817601383314, 1.8787878080049896, 1.9393938500035603, 1.9696969063938021, 2.0, 2.0, 2.0, 2.0],
        [1.0, 1.0, 1.0000000000000002, 0.9999999999999999, 0.9999999999999998, 1.0000000000000002, 0.9999999999999982, 0.9999999999999997, 1.0, 0.9999999999999993, 1.0, 1.0, 1.0]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(edge, out _)).IsFalse();

        var x = Math.Cos(.005);
        var y = Math.Sin(.005);
        var arc = new BSplineCurve(2, [new(500 * x, -500 * y, 0), new(500 / x, 0, 0), new(500 * x, 500 * y, 0)],
            [0, 0, 0, 1, 1, 1], [1, x, 1]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(arc, out var circle)).IsTrue();
        await Assert.That(circle.Radius).IsEqualTo(500d).Within(5e-4);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_single_pole_displaced_between_all_the_direction_samples(bool normal)
    {
        var arc = Quarter(0).InsertKnots([.1, .101, .102, .103]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(arc, out var circle)).IsTrue();
        await Assert.That(circle.Radius).IsEqualTo(500d).Within(5e-7);
        var poles = arc.ControlPoints.ToArray();
        var radial = poles[3].OffsetFrom(new(700, 200, 50));
        poles[3] = normal ? poles[3].Along(new(0, 0, 1), 1) : poles[3].Along(radial, 1 / radial.Length);
        var moved = new BSplineCurve(2, poles, arc.Knots, arc.Weights);
        for (var i = 0; i <= 64; i++)
            await Assert.That(Gap(arc, moved, i / 64d)).IsLessThanOrEqualTo(5e-10);
        await Assert.That(Gap(arc, moved, .1015)).IsGreaterThan(.5);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(moved, out _)).IsFalse();
    }

    [Test]
    public async Task Should_prove_even_a_cubic_span_that_agrees_at_its_midpoint_and_every_direction_sample()
    {
        var w = Math.Sqrt(.5);
        var v = (1 + 2 * w) / 3;
        var a = 500 * (2 * w / (1 + 2 * w));
        var arc = new BSplineCurve(3, [new(500, 0, 0), new(500, a, 0), new(a, 500, 0), new(0, 500, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], [1, v, v, 1]).InsertKnots([.1, .1, .1, .103, .103, .103]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(arc, out _)).IsTrue();
        // Equal and opposite homogeneous displacements cancel at the midpoint of the tiny span.
        var poles = arc.ControlPoints.ToArray();
        poles[4] = poles[4].Along(new(1, 0, 0), 1 / arc.Weights[4]);
        poles[5] = poles[5].Along(new(1, 0, 0), -1 / arc.Weights[5]);
        var moved = new BSplineCurve(3, poles, arc.Knots, arc.Weights);
        for (var i = 0; i <= 64; i++)
            await Assert.That(Gap(arc, moved, i / 64d)).IsLessThanOrEqualTo(5e-10);
        await Assert.That(Gap(arc, moved, .1015)).IsLessThanOrEqualTo(5e-10);
        await Assert.That(Gap(arc, moved, .10075)).IsGreaterThan(.2);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(moved, out _)).IsFalse();
    }

    [Test]
    public async Task Should_prove_the_active_domain_of_an_unclamped_full_turn_and_refuse_a_moved_pole()
    {
        var w = Math.Sqrt(.5);
        Point3d[] poles =
        [
            new(-1, -132, 152.7), new(-1, -132, 154.7), new(-3, -132, 154.7),
            new(-5, -132, 154.7), new(-5, -132, 152.7), new(-5, -132, 150.7),
            new(-3, -132, 150.7), new(-1, -132, 150.7), new(-1, -132, 152.7),
        ];
        var spline = BSplineCurve.CreateUnclamped(2, poles, [-.25, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1.25],
            [1, w, 1, w, 1, w, 1, w, 1]);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(spline, out var circle)).IsTrue();
        await Assert.That(circle.Radius).IsEqualTo(2d).Within(2e-9);
        await Assert.That(circle.Center.OffsetFrom(new(-3, -132, 152.7)).Length).IsLessThanOrEqualTo(2e-9);
        poles[4] = poles[4].Along(new(-1, 0, 0), 1);
        var moved = BSplineCurve.CreateUnclamped(2, poles, spline.Knots, spline.Weights);
        await Assert.That(StepGeometryReader.TryReadSplineCircle(moved, out _)).IsFalse();
    }

    private static double Gap(BSplineCurve a, BSplineCurve b, double parameter) =>
        a.Evaluate(parameter).OffsetFrom(b.Evaluate(parameter)).Length;

    private static BSplineCurve Quarter(double shift) =>
        new(2, [new(1200 + shift, 200, 50), new(1200 + shift, 700, 50), new(700 + shift, 700, 50)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
}
