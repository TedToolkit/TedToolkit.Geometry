using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PointRoundTests
{
    private const double Tip = 62 + 1d / 6;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("torus-plane")]
    [Arguments("cylinder-cylinder")]
    public async Task Should_match_the_native_stationary_round_in_both_chain_orders(string key)
    {
        var data = (await SolidCoreReference.ReadObservations("point_rounds", "TEDTOOLKIT_POINT_ROUNDS_SOLIDCORE_REFERENCE"))[key];
        var center = Read(data, 0);
        var (regular, collapsed) = KnifeCornerSupports(key);
        var start = Read(data, 6);
        var end = Read(data, 9);
        var hint = center.Along(new(.1, -.2, .3), 1e-8);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(regular, collapsed, hint, start, end, out var result)).IsTrue();
        var patch = result!;
        await Assert.That(patch.ArcOnFirstSupport).IsFalse();
        await Close(patch.Ball.Center.OffsetFrom(center).Length, 0);
        await Close(patch.Ball.Radius, 2);
        await Close(patch.Pole.OffsetFrom(Read(data, 3)).Length, 0);
        for (var i = 12; i < data.Length; i += 11)
        {
            var (point, du, dv) = patch.Surface.EvaluateWithDerivatives(data[i], data[i + 1]);
            await Close(point.OffsetFrom(Read(data, i + 2)).Length, 0);
            await Close(du.Subtract(Read(data, i + 5).OffsetFrom(default)).Length, 0);
            await Close(dv.Subtract(Read(data, i + 8).OffsetFrom(default)).Length, 0);
        }
        await CheckContacts(patch, regular, collapsed);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(collapsed, regular, hint, start, end, out var swapped)).IsTrue();
        await Assert.That(swapped!.ArcOnFirstSupport).IsTrue();
        await Close(swapped.Surface.Evaluate(.33, .61).OffsetFrom(patch.Surface.Evaluate(.33, .39)).Length, 0);
    }

    [Test]
    [Arguments("plane")]
    [Arguments("sphere")]
    [Arguments("cone")]
    public async Task Should_find_an_isolated_station_on_the_collapsed_axis(string type)
    {
        var (regular, axis, radius, z) = type switch
        {
            "plane" => (new RollingBallSupport(new PlanarSurface3d(default, X, Y), 2), default(Point3d), 2d, 2d),
            "sphere" => (new(new SphereSurface3d(Frame3d.Identity, 3), 2), new(3, 0, 0), 2d, 4d),
            "cone" => (new(new ConeSurface3d(Frame3d.Identity, 3, Math.Atan(.5)), 1), new(4, 0, 0), 1d, 2 - Math.Sqrt(5)),
            _ => throw new ArgumentOutOfRangeException(nameof(type)),
        };
        var center = axis.Along(Z, z);
        var collapsed = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity.Translate(axis.OffsetFrom(default)), radius), -radius);
        var start = center.Along(X, -radius);
        var end = center.Along(Y, radius);
        var hint = center.Along(new(.7, .1, -.2), 1e-8);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(regular, collapsed, hint, start, end, out var result)).IsTrue();
        await Close(result!.Ball.Center.OffsetFrom(center).Length, 0);
        await CheckContacts(result, regular, collapsed);
    }

    [Test]
    public async Task Should_write_the_octant_as_a_spline_with_a_singular_trim_and_mesh_its_area()
    {
        var plane = new RollingBallSupport(new PlanarSurface3d(default, X, Y), 2);
        var cylinder = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity, 2), -2);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(cylinder, plane, new(0, 0, 2), new(2, 0, 2), new(0, 2, 2),
            out var result)).IsTrue();
        var patch = result!;
        var record = BrepConverter.ToRecord(patch.ToBrep());
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Single().SurfaceLabel).IsTypeOf<BallPatchSurfaceRecord>();
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        await Assert.That(record.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
        var file = new StepPart21Writer();
        var items = new StepGeometryWriter(file).AddBrep(record);
        var exchange = StepPart21.Parse(file.WriteFile("point-round.stp", "AUTOMOTIVE_DESIGN"));
        var reader = new StepGeometryReader(exchange);
        var face = exchange.Entities[items.Faces.Single()];
        var id = ((Reference)face.Parameters[2]).Id;
        await Assert.That(reader.ReadSurface(id)).IsTypeOf<BSplineSurface>();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(3);
        var restored = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(restored.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
        await Close(BrepOperations.Measure(restored, 1e-9).SurfaceArea, Math.Tau, 2e-8);
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(1);
        await Close(observed.Area, Math.Tau, .01);
    }

    [Test]
    public async Task Should_refuse_nontransverse_or_degenerate_contacts()
    {
        var cylinder = new RollingBallSupport(new CylinderSurface3d(Frame3d.Identity, 2), -2);
        var coincident = new RollingBallSupport(new PlanarSurface3d(new(-2, 0, 0), Y, Z), 2);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(cylinder, coincident, default, new(2, 0, 0), new(0, 2, 0), out _)).IsFalse();
        var torus = new RollingBallSupport(new TorusSurface3d(Frame3d.Identity, 5, 2), -2);
        var tangent = new RollingBallSupport(new PlanarSurface3d(new(3, 0, 0), Y, Z), 2);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(torus, tangent, new(5, 0, 0), new(7, 0, 0), new(5, 0, 2), out _)).IsFalse();
        var crossing = new RollingBallSupport(new PlanarSurface3d(default, X, Y), 2);
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(cylinder, crossing, new(0, 0, 3), new(2, 0, 2), new(0, 2, 2), out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryCreatePointRound(cylinder, crossing, new(0, 0, 2), new(0, 0, 4), new(0, 2, 2), out _)).IsFalse();
        await Assert.That(BSplineSurface.TryCreateSphericalTriangle(default, 1, Z, X, X.Scale(-1), out _)).IsFalse();
        await Assert.That(BSplineSurface.TryCreateSphericalTriangle(default, 1, Z, X, Z, out _)).IsFalse();
        await Assert.That(BSplineSurface.TryCreateSphericalTriangle(default, 1, Z, X, Y, out var triangle)).IsTrue();
        await Assert.That((triangle!.DegreeU, triangle.DegreeV)).IsEqualTo((4, 2));
        await Close(triangle.Evaluate(.4, .72).OffsetFrom(default).Length, 1);
    }

    private static (RollingBallSupport Regular, RollingBallSupport Collapsed) KnifeCornerSupports(string key)
    {
        if (key == "torus-plane")
            return (new(new PlanarSurface3d(new(0, -21, 0), X, Z), -2),
                new(new TorusSurface3d(Frame3d.Identity.Translate(new(Tip, -21, 8)), 23, 2), -2));
        Frame3d.TryCreate(new(0, -19, 8), Y, Z, out var frame);
        return (new(new CylinderSurface3d(Frame3d.Identity.Translate(new(Tip, -21, 0)), 21), 2),
            new(new CylinderSurface3d(frame, 2), -2));
    }

    private static async Task CheckContacts(PointRoundPatch patch, RollingBallSupport regular, RollingBallSupport collapsed)
    {
        await Check(patch.Pole, regular);
        var curve = patch.CreateContactArc();
        foreach (var u in new[] { 0d, .12, .53, .86, 1d })
        {
            await Check(curve.Evaluate(u), collapsed);
            var (point, du, dv) = patch.Surface.EvaluateWithDerivatives(u, .6);
            var radius = point.OffsetFrom(patch.Ball.Center);
            await Close(radius.Length, patch.Ball.Radius);
            du.Cross(dv).TryNormalizeDirection(out var normal);
            await Close(Math.Abs(radius.Dot(normal)), patch.Ball.Radius);
        }

        async Task Check(Point3d point, RollingBallSupport support)
        {
            var projector = new SurfaceProjector(support.Surface);
            await Assert.That(projector.TryProject(point, out var contact, 1e-8)).IsTrue();
            var (_, du, dv) = support.Surface.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
            du.Cross(dv).TryNormalizeDirection(out var normal);
            await Close(patch.Ball.Center.OffsetFrom(point).Dot(normal), support.SignedOffset);
        }
    }

    private static Point3d Read(double[] data, int i) => new(data[i], data[i + 1], data[i + 2]);

    private static async Task Close(double actual, double expected, double tolerance = 1e-9) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance * Math.Max(1, Math.Abs(expected)));
}
