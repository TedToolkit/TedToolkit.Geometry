using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectAndTrimTests
{
    private const string Fixture = "project_and_trim";
    private const string Reference = "TEDTOOLKIT_PROJECT_AND_TRIM_REFERENCE";
    private static readonly Vector3d Axis = new(0, 0, 1);

    [Test]
    [Arguments("left", .25, .5)]
    [Arguments("right", .25, -.5)]
    [Arguments("reverse-axis", .25, -.5)]
    [Arguments("end", 1, -.5)]
    [Arguments("beyond", 2, -.5)]
    [Arguments("before", -3, 1)]
    [Arguments("on", .25, 1e-7)]
    [Arguments("collapsed", .25, 1)]
    [Arguments("closed-corner", -1, -1)]
    [Arguments("closed-shift", -1, -1)]
    [Arguments("closed-edge", .5, -1)]
    public async Task Should_classify_the_viewed_side_like_the_pinned_curve_solver(string name, double x, double y)
    {
        ICurve3d curve = name switch
        {
            "collapsed" => new LineSegment3d(default, new(0, 0, 1)),
            "closed-corner" or "closed-edge" => Square(0),
            "closed-shift" => Square(1),
            _ => new LineSegment3d(new(-1, 0, 0), new(1, 0, 0)),
        };
        var direction = name == "reverse-axis" ? new Vector3d(0, 0, -3) : Axis;
        var native = await SolidCoreReference.ReadObservations(Fixture, Reference);
        var side = curve.ClassifyProjectedSide(new(x, y, 3), direction);
        await Assert.That(side.HasValue ? (int)side.Value : 0).IsEqualTo((int)native[$"side-{name}"].Single());
    }

    [Test]
    [Arguments("keep-line", false, ProjectedTrimMode.KeepReferenceSide, 40)]
    [Arguments("delete-line", false, ProjectedTrimMode.RemoveReferenceSide, 60)]
    [Arguments("split-line", false, ProjectedTrimMode.Split, 100)]
    [Arguments("keep-disc", true, ProjectedTrimMode.KeepReferenceSide, 4 * Math.PI)]
    [Arguments("delete-disc", true, ProjectedTrimMode.RemoveReferenceSide, 100 - 4 * Math.PI)]
    [Arguments("split-disc", true, ProjectedTrimMode.Split, 100)]
    [Arguments("keep-two-sheets", false, ProjectedTrimMode.KeepReferenceSide, 80)]
    [Arguments("split-two-sheets", false, ProjectedTrimMode.Split, 200)]
    public async Task Should_keep_remove_or_split_a_projected_planar_cut(string name, bool closed, ProjectedTrimMode mode,
        double exactArea)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[$"{name}-inserted"];
        var multiple = name.EndsWith("two-sheets", StringComparison.Ordinal);
        var input = multiple ? BrepPrimitives.CreatePlanarFaces([.. Rectangle(0), .. Rectangle(12)]) :
            BrepPrimitives.CreatePlanarRectangle(new(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 10, 10));
        var record = BrepConverter.ToRecordWithRadialUses(input);
        ICurve3d cutter = closed
            ? new Circle3d(Frame3d.Identity.Translate(new(5, 5, 3)), 2)
            : new LineSegment3d(new(-4, 4, 3), new(multiple ? 26 : 14, 4, 3));
        var reference = closed ? new Point3d(5.5, 5, 2) : new(5, mode == ProjectedTrimMode.Split ? 4 : 2, 2);
        var result = BrepOperations.ProjectAndTrim(record, CurveConverter.ToRecord(cutter), Axis, reference, mode);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var open = Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(open).IsEqualTo((int)native[3]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[4] != 0);
        var measured = BrepOperations.Measure(result, relativeTolerance: 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[6]).Within(1e-5);
        await Assert.That(measured.SurfaceArea).IsEqualTo(exactArea).Within(1e-7);
        await Assert.That(input.Faces.Length).IsEqualTo(multiple ? 2 : 1);
        await Assert.That(input.GetSurfaceArea()).IsEqualTo(multiple ? 200d : 100d).Within(1e-8);
    }

    private static BSplineCurve Square(int phase)
    {
        Point3d[] vertices = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        return new(1, Enumerable.Range(phase, 5).Select(i => vertices[i % 4]).ToArray(), [0, 0, 1, 2, 3, 4, 4]);
    }

    private static ICurve3d[] Rectangle(double x)
    {
        Point3d[] corners = [new(x, 0, 0), new(x + 10, 0, 0), new(x + 10, 10, 0), new(x, 10, 0)];
        return Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % 4])).ToArray();
    }
}
