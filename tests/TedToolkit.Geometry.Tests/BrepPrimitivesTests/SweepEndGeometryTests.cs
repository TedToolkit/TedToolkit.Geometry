using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SweepEndGeometryTests
{
    private const string Fixture = "sweep_end_geometry";
    private const string Reference = "TEDTOOLKIT_SWEEP_END_GEOMETRY_REFERENCE";
    private static readonly Line3d ZAxis = new(default, new(0, 0, 1));

    [Test]
    [Arguments("vertex-translate-at-limit", .5, .25)]
    [Arguments("vertex-translate-short", .499, .25)]
    [Arguments("vertex-translate-zero", 0.0, 0.0)]
    public async Task Should_match_linear_vertex_threshold_and_segment(string name, double length, double tolerance)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var source = new BrepVertex(length == 0 ? default : new(3, -2, 1)) { Tolerance = tolerance };
        var body = new Brep([source], [], [], [], [], []);
        var ok = body.TryTranslateVertex(new(0), new(0, 0, length), out var result);
        await Assert.That(ok).IsEqualTo(native[0] != 0);
        if (!ok)
            return;
        await Assert.That(result.Tolerance).IsEqualTo(native[1]);
        await CheckPoint(result.Point, native, 2);
        var hasSegment = body.TryTranslateVertexAsSegment(new(0), new(0, 0, length), out var segment);
        await Assert.That(hasSegment).IsEqualTo(native[5] != 0);
        if (hasSegment)
        {
            await CheckPoint(segment.Start, native, 6);
            await CheckPoint(segment.End, native, 9);
        }
        await Assert.That(body.GetVertex(new(0)).Point).IsEqualTo(source.Point);
    }

    [Test]
    [Arguments("vertex-negative-rotation", 2.0, .01, -90)]
    [Arguments("vertex-stationary-rotation", 0.0, .2, 90)]
    [Arguments("vertex-full-rotation", 2.0, .2, 360)]
    public async Task Should_match_rotated_vertex_and_full_turn_identity(string name, double radius, double tolerance, double degrees)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var source = new BrepVertex(new(radius, 0, 3)) { Tolerance = tolerance };
        var body = new Brep([source], [], [], [], [], []);
        var ok = body.TryRotateVertex(new(0), ZAxis, Radians(degrees), out var result);
        await Assert.That(ok).IsEqualTo(native[0] != 0);
        if (!ok)
            return;
        await Assert.That(result.Tolerance).IsEqualTo(native[1]);
        await CheckPoint(result.Point, native, 2);
        if (degrees == 360)
            await Assert.That(result.Point).IsEqualTo(source.Point);
    }

    [Test]
    [Arguments("edge-translate-at-limit")]
    [Arguments("edge-translate-short")]
    [Arguments("edge-translate-rational")]
    [Arguments("edge-translate-signed")]
    [Arguments("edge-rotate-trimmed")]
    [Arguments("edge-rotate-crossing")]
    [Arguments("edge-rotate-axial")]
    [Arguments("edge-rotate-full")]
    public async Task Should_match_terminal_edge_geometry_in_its_original_interval(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var curve = ReadCurve(name);
        var interval = new ParameterInterval(.2, .8);
        var start = new BrepVertex(curve.Evaluate(interval.Min)) { Tolerance = 1 };
        var end = new BrepVertex(curve.Evaluate(interval.Max));
        var tolerance = name is "edge-rotate-axial" or "edge-rotate-full" ? 1e-6 : .125;
        var edge = new BrepEdge(curve, interval, new(0), new(1)) { Tolerance = tolerance };
        var body = new Brep([start, end], [edge], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var ok = name.StartsWith("edge-translate", StringComparison.Ordinal)
            ? body.TryTranslateEdge(new(0), new(0, 0, name == "edge-translate-short" ? .249 : .25), out var result)
            : body.TryRotateEdge(new(0), ZAxis, Radians(name == "edge-rotate-full" ? 360 : 90), out result);
        await Assert.That(ok).IsEqualTo(native[0] != 0);
        if (!ok || result is null)
            return;
        await Assert.That(result.Tolerance).IsEqualTo(native[1]);
        await Assert.That(result.Interval).IsEqualTo(interval);
        for (var i = 0; i < 3; i++)
            await CheckPoint(result.Curve.Evaluate(interval.Evaluate(i / 2d)), native, 2 + 3 * i);
        if (curve is BSplineCurve or HomogeneousBSplineCurve)
        {
            await Assert.That(result.Curve.DomainStart).IsEqualTo(interval.Min);
            await Assert.That(result.Curve.DomainEnd).IsEqualTo(interval.Max);
        }
        if (name == "edge-translate-signed")
            await Assert.That(result.Curve).IsTypeOf<HomogeneousBSplineCurve>();
        await Assert.That(body.GetEdge(new(0)).Curve).IsSameReferenceAs(curve);
    }

    [Test]
    [Arguments("face-translate-at-limit", .25)]
    [Arguments("face-translate-short", .249)]
    [Arguments("face-negative-rotation", -90.0)]
    [Arguments("face-full-rotation", -360.0)]
    public async Task Should_match_the_moved_face_support_and_preserve_uv(string name, double amount)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var domain = new Bounds2d(-1, -.5, 2, 3);
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, .5, 0));
        var body = new Brep([], [], [], [new(plane, domain, [])], [], [], .125);
        var ok = name.StartsWith("face-translate", StringComparison.Ordinal)
            ? body.TryTranslateFaceSupport(new(0), new(0, 0, amount), out var result)
            : body.TryRotateFaceSupport(new(0), ZAxis, Radians(amount), out result);
        await Assert.That(ok).IsEqualTo(native[0] != 0);
        if (!ok || result is null)
            return;
        await Assert.That(body.Tolerance).IsEqualTo(native[1]);
        await Assert.That(result.Domain).IsEqualTo(domain);
        await Assert.That(result.Plane).IsNotNull();
        await CheckPoint(result.Evaluate(domain.Min), native, 2);
        await CheckPoint(result.Evaluate(new(.5, 1)), native, 5);
        await CheckPoint(result.Evaluate(domain.Max), native, 8);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_terminal_plane_chart_after_selected_sweep_and_record_exchange(bool rotate)
    {
        Point3d[] corners = [new(0, 0, 1), new(3, 0, 1), new(3, 2, 1), new(0, 2, 1)];
        ICurve3d[] edges = new ICurve3d[corners.Length];
        for (var i = 0; i < corners.Length; i++)
            edges[i] = new LineSegment3d(corners[i], corners[(i + 1) % corners.Length]);
        var source = BrepPrimitives.CreatePlanarFaces(edges);
        var face = new BrepFaceId(0);
        var selection = new BrepSweepSelection(source, faces: [face]);
        var axis = new Line3d(new(0, -3, 1), new(1, 0, 0));
        var distance = new Vector3d(0, 0, 4);
        var body = rotate
            ? BrepPrimitives.CreateNonManifoldRotationalSweep(source, selection, axis.Origin, axis.Direction, 35, stitch: false)
            : BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, distance, distance.Length, stitch: false);
        var exists = rotate
            ? source.TryRotateFaceSupport(face, axis, Radians(35), out var expected)
            : source.TryTranslateFaceSupport(face, distance, out expected);
        await Assert.That(exists).IsTrue();

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(body)))!;
        var reloaded = BrepConverter.ToKernel(record, validateTopology: true);
        var terminal = reloaded.Faces.ToArray().Skip(source.Faces.Length).Single(candidate => candidate.Plane is not null);
        await Assert.That(terminal.ModeledDomain!.Value).IsEqualTo(expected!.Domain);
        var (u, v) = (terminal.Surface.DomainU, terminal.Surface.DomainV);
        Point2d parameter = new(double.Lerp(u.Start, u.End, .27), double.Lerp(v.Start, v.End, .62));
        await Assert.That(terminal.Plane!.Evaluate(parameter.X, parameter.Y)
            .OffsetFrom(expected.Evaluate(parameter)).Length).IsLessThan(1e-10);
    }

    private static ICurve3d ReadCurve(string name)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        return name switch
        {
            "edge-translate-signed" => new HomogeneousBSplineCurve(2,
                [new(new(1, 0, 0), 1), new(new(-.5, -.5, 0), -.25), new(new(3, 0, 1), 1)], knots),
            "edge-translate-rational" or "edge-rotate-full" => new BSplineCurve(2,
                [new(1, 0, 0), new(2, 2, 0), new(3, 0, 1)], knots, [1, .625, 1]),
            "edge-rotate-axial" => new LineSegment3d(new(0, 0, 1), new(0, 0, 3)),
            "edge-rotate-crossing" => new LineSegment3d(new(-1, 0, 0), new(1, 0, 0)),
            _ => new LineSegment3d(new(1, 0, 0), new(3, 0, 1)),
        };
    }

    private static async Task CheckPoint(Point3d actual, double[] native, int i) =>
        await Assert.That(actual.OffsetFrom(new(native[i], native[i + 1], native[i + 2])).Length).IsLessThan(1e-10);

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
