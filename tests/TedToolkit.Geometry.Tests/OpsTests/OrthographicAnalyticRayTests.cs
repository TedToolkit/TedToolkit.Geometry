using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicAnalyticRayTests
{
    private static readonly Frame3d Side = Frame3d.TryCreate(default, new(0, 1, 0), new(0, 0, 1), out var frame)
        ? frame : throw new InvalidOperationException("The side camera frame is invalid.");

    [Test]
    [Arguments("cylinder-cross")]
    [Arguments("cylinder-grazing")]
    [Arguments("cylinder-miss")]
    [Arguments("cone-flank")]
    [Arguments("cone-beyond-trim")]
    [Arguments("torus-hole")]
    [Arguments("torus-tube")]
    [Arguments("thin-torus")]
    public async Task Should_match_pinned_visibility_for_recognized_analytic_supports(string name)
    {
        var native = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        var expected = native[$"projected-analytic-ray-{name}"];
        (Brep Body, Frame3d View, Point3d Start, Point3d End) scene = name switch
        {
            "cylinder-cross" => Cylinder(.4),
            "cylinder-grazing" => Cylinder(2),
            "cylinder-miss" => Cylinder(2.1),
            "cone-flank" => Cone(.4, 1, 3),
            "cone-beyond-trim" => Cone(.05, 8, 9),
            "torus-hole" => Torus(5, .5),
            "torus-tube" => Torus(5, 5.1),
            "thin-torus" => Torus(100_000, 100_000.1),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var track = new OrthographicOcclusionTrackRecord(new(CurveConverter.ToRecord(new LineSegment3d(scene.Start, scene.End)), new(0, 1)));
        var result = OrthographicOcclusionOperations.Classify([track], [BrepConverter.ToRecord(scene.Body)],
            FrameConverter.ToRecord(scene.View)).Single();
        for (var i = 0; i < expected.Length; i++)
        {
            var t = (i + 1) / 4d;
            var piece = result.First(span => span.Interval.Contains(t));
            await Assert.That(piece.Visibility).IsEqualTo((OrthographicVisibility)expected[i]).Because($"{name} at {t:G}");
        }
    }

    [Test]
    [Arguments(100_000, 1, 99_995, 10, 4, 6, 1e-5)]
    [Arguments(1_000_000, .1, 999_999, 2, .9, 1.1, 1e-3)]
    [Arguments(4_000, .01, 0, 8_000, 3_999.99, 4_000.01, 1e-6)]
    public async Task Should_find_both_thin_tube_crossings_over_the_pinned_root_ranges(double major, double minor,
        double origin, double end, double first, double second, double tolerance)
    {
        var roots = new OrthographicRayRoot[16];
        var torus = new TorusSurface3d(Frame3d.Identity, major, minor);
        await Assert.That(OrthographicAnalyticRays.TryFind(torus, new(new(origin, 0, 0), new(1, 0, 0)), new(0, end),
            roots, out var count, default)).IsTrue();
        var transverse = roots.Take(count).Where(root => !root.Grazing).Select(root => root.Depth).ToArray();
        await Assert.That(transverse.Length).IsEqualTo(2);
        await Assert.That(transverse[0]).IsEqualTo(first).Within(tolerance);
        await Assert.That(transverse[1]).IsEqualTo(second).Within(tolerance);
    }

    [Test]
    public async Task Should_exclude_the_opposite_cone_nappe_and_keep_an_in_range_tangency()
    {
        var roots = new OrthographicRayRoot[16];
        var range = new ParameterInterval(0, 12);
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.PI / 4);
        await Assert.That(OrthographicAnalyticRays.TryFind(cone, new(new(-6, 0, -2), new(1, 0, 0)), range,
            roots, out var count, default)).IsTrue();
        await Assert.That(count).IsEqualTo(0);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        await Assert.That(OrthographicAnalyticRays.TryFind(cylinder, new(new(-6, 2, 0), new(1, 0, 0)), range,
            roots, out count, default)).IsTrue();
        await Assert.That(count).IsEqualTo(1);
        await Assert.That(roots[0]).IsEqualTo(new OrthographicRayRoot(6, true));
    }

    private static (Brep, Frame3d, Point3d, Point3d) Cylinder(double y) =>
        (BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 5), Side, new(-6, y, 1), new(-6, y, 3));

    private static (Brep, Frame3d, Point3d, Point3d) Cone(double y, double from, double to) =>
        (BrepPrimitives.CreateCone(Frame3d.Identity, 3, 1, 5), Side, new(-6, y, from), new(-6, y, to));

    private static (Brep, Frame3d, Point3d, Point3d) Torus(double major, double x) =>
        (BrepPrimitives.CreateTorus(Frame3d.Identity, major, 1), Frame3d.Identity, new(x, .2, -3), new(x, .6, -3));
}
