using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RevolvedEdgeSheetTests
{
    private const string Fixture = "revolved_edge_and_vertex";
    private const string Reference = "TEDTOOLKIT_REVOLVED_EDGE_AND_VERTEX_REFERENCE";
    private static readonly Line3d ZAxis = new(default, new(0, 0, 1));

    [Test]
    [Arguments("cylinder-quarter")]
    [Arguments("negative-cone")]
    [Arguments("full-cylinder")]
    [Arguments("radial-sector")]
    [Arguments("radial-disk")]
    [Arguments("radial-annulus")]
    [Arguments("cone-tip")]
    [Arguments("axis-crossing")]
    [Arguments("axis-edge")]
    [Arguments("curved-contact")]
    [Arguments("trimmed-meridian")]
    [Arguments("closed-meridian")]
    public async Task Should_match_the_native_revolved_edge_and_boundaries(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var (curve, interval, angle) = ReadEdge(name);
        var start = new BrepVertex(curve.Evaluate(interval.Min)) { Tolerance = .002 };
        var end = new BrepVertex(curve.Evaluate(interval.Max)) { Tolerance = .003 };
        var closed = name == "closed-meridian";
        var edge = new BrepEdge(curve, interval, new(0), new(closed ? 0 : 1)) { Tolerance = .001 };
        var wire = new Brep(closed ? [start] : [start, end], [edge], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var ok = wire.TryRevolveEdgeAsSheet(new(0), ZAxis, angle, out var result);
        await Assert.That(ok).IsEqualTo(native[0] == 1);
        if (!ok || result is null)
        {
            await Assert.That(result).IsNull();
            return;
        }

        await Assert.That(wire.GetEdge(new(0))).IsEqualTo(edge);
        var sheet = result.Sheet;
        var normal = new Vector3d(native[5], native[6], native[7]);
        await Assert.That(result.Normal.Subtract(normal).Length).IsLessThan(2e-8);
        BrepEdgeId?[] roles = [result.SourceBoundary, result.RotatedBoundary, result.StartOrbit, result.EndOrbit];
        var offset = 11;
        for (var i = 0; i < roles.Length; i++)
        {
            await Assert.That(roles[i].HasValue).IsEqualTo(native[1 + i] != 0).Because($"boundary role {i}");
            if (roles[i] is not { } id)
                continue;
            var generated = sheet.GetEdge(id);
            await Assert.That(generated.Tolerance).IsEqualTo(native[i < 2 ? 8 : i + 7]);
            Point3d[] expected = [ReadPoint(native, offset), ReadPoint(native, offset + 3), ReadPoint(native, offset + 6)];
            Point3d[] actual = [generated.Curve.Evaluate(generated.Interval.Min), generated.Curve.Evaluate(generated.Interval.Midpoint),
                generated.Curve.Evaluate(generated.Interval.Max)];
            var forward = actual[0].OffsetFrom(expected[0]).Length <= actual[0].OffsetFrom(expected[^1]).Length;
            await Assert.That(actual[0].OffsetFrom(forward ? expected[0] : expected[^1]).Length).IsLessThan(2e-8);
            await Assert.That(actual[1].OffsetFrom(expected[1]).Length).IsLessThan(2e-8);
            await Assert.That(actual[^1].OffsetFrom(forward ? expected[^1] : expected[0]).Length).IsLessThan(2e-8);
            offset += 9;
        }

        var face = sheet.GetFace(new(0));
        var surface = face.Surface;
        var loop = sheet.GetLoop(face.Loops[0]);
        foreach (var trim in loop.Edges.ToArray())
        {
            var boundary = sheet.GetEdge(trim.Edge);
            var t = boundary.Interval.Evaluate(.23);
            var uv = trim.ParameterCurve.Evaluate(t);
            var lift = surface.Evaluate(uv.X, uv.Y);
            await Assert.That(lift.OffsetFrom(boundary.Curve.Evaluate(t)).Length).IsLessThan(1e-9);
        }
        if (name == "radial-disk")
            await Assert.That(sheet.Edges.Length).IsEqualTo(1);
        if (name == "cone-tip")
            await Assert.That(loop.TrimCount).IsEqualTo(4);
        if (name == "curved-contact")
        {
            var contact = surface.Evaluate(surface.DomainU.Start, surface.ActiveSurfaceBounds.V.Midpoint);
            await Assert.That(double.Hypot(contact.X, contact.Y)).IsLessThan(1e-10);
            await Assert.That(surface.Evaluate(surface.DomainU.End, surface.ActiveSurfaceBounds.V.Midpoint)
                .OffsetFrom(contact).Length).IsLessThan(1e-10);
        }

        var reloaded = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(sheet)))!;
        reloaded.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.TessellateAll(reloaded, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        if (name == "radial-annulus")
            await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(8 * Math.PI).Within(.5);
    }

    /// <summary>Distinguishes the native interior crossing from a stationary edge and a supported tangent contact.</summary>
    [Test]
    [Arguments("axis-crossing", true)]
    [Arguments("axis-edge", false)]
    [Arguments("curved-contact", false)]
    public async Task Should_report_only_the_certified_interior_rotation_axis_crossing(string name, bool crosses)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var (curve, interval, angle) = ReadEdge(name);
        var start = new BrepVertex(curve.Evaluate(interval.Min)) { Tolerance = .002 };
        var end = new BrepVertex(curve.Evaluate(interval.Max)) { Tolerance = .003 };
        var edge = new BrepEdge(curve, interval, new(0), new(1)) { Tolerance = .001 };
        var wire = new Brep([start, end], [edge], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

        var success = wire.TryRevolveEdgeAsSheet(new(0), ZAxis, angle, out var result, out var refusal);

        BrepRevolvedEdgeSheetRefusal? expected = crosses ? BrepRevolvedEdgeSheetRefusal.EdgeCrossesRotationAxis : null;
        await Assert.That(success).IsEqualTo(native[0] == 1);
        await Assert.That(result is not null).IsEqualTo(success);
        await Assert.That(refusal).IsEqualTo(expected);
        await Assert.That(wire.GetEdge(new(0))).IsEqualTo(edge);
    }

    [Test]
    [Arguments("vertex-quarter", 2.0, .01, 90.0)]
    [Arguments("vertex-full-turn", 2.0, .01, 360.0)]
    [Arguments("vertex-axis", 0.0, 0.0, 90.0)]
    [Arguments("vertex-under-tolerance", .0625, .125, 90.0)]
    [Arguments("vertex-at-tolerance", .125, .125, 90.0)]
    [Arguments("vertex-oblique", 0.0, .01, -60.0)]
    public async Task Should_match_the_native_vertex_orbit(string name, double radius, double tolerance, double degrees)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var oblique = name == "vertex-oblique";
        var point = oblique ? new Point3d(4, .5, 2.2) : new(radius, 0, 3);
        var axis = oblique ? new Line3d(new(1, -1, .5), new(0, 2, 1)) : ZAxis;
        var vertex = new BrepVertex(point) { Tolerance = tolerance };
        var body = new Brep([vertex], [], [], [], [], []);
        var success = body.TryRevolveVertex(new(0), axis, degrees * (Math.PI / 180), out var orbit);
        await Assert.That(success).IsEqualTo(native[0] == 1);
        if (!success)
            return;
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(native[1]);
        for (var i = 0; i < 3; i++)
        {
            var p = orbit.Circle.Evaluate(orbit.EndAngleRadians * i / 2);
            await Assert.That(p.OffsetFrom(ReadPoint(native, 2 + 3 * i)).Length).IsLessThan(2e-9);
        }
    }

    private static (ICurve3d Curve, ParameterInterval Interval, double Radians) ReadEdge(string name) => name switch
    {
        "cylinder-quarter" => Line(new(2, 0, 1), new(2, 0, 4), 90),
        "negative-cone" => Line(new(1, 0, 1), new(3, 0, 4), -60),
        "full-cylinder" => Line(new(2, 0, 1), new(2, 0, 4), 360),
        "radial-sector" => Line(new(3, 0, 2), new(1, 0, 2), 120),
        "radial-disk" => Line(new(0, 0, 2), new(3, 0, 2), 360),
        "radial-annulus" => Line(new(1, 0, 2), new(3, 0, 2), 360),
        "cone-tip" => Line(default, new(2, 0, 3), 90),
        "axis-crossing" => Line(new(-1, 0, 2), new(1, 0, 2), 90),
        "axis-edge" => Line(new(0, 0, 1), new(0, 0, 4), 90),
        "curved-contact" => (new BSplineCurve(2, [new(1, 0, 0), new(-1, 0, 1.5), new(1, 0, 3)], [0, 0, 0, 1, 1, 1]),
            new(0, 1), Math.PI / 2),
        "trimmed-meridian" => (new BSplineCurve(2, [new(2, 0, 0), new(1.5, 0, 1), new(3, 0, 3)], [0, 0, 0, 1, 1, 1], [1, .67, 1]),
            new(.2, .8), Math.PI / 2),
        "closed-meridian" => ClosedMeridian(),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static (ICurve3d Curve, ParameterInterval Interval, double Radians) Line(Point3d a, Point3d b, double degrees) =>
        (new LineSegment3d(a, b), new(0, 1), degrees * (Math.PI / 180));

    private static (ICurve3d Curve, ParameterInterval Interval, double Radians) ClosedMeridian()
    {
        if (!Frame3d.TryCreate(new(4, 0, 0), new(1, 0, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("The meridian frame is invalid.");
        var curve = new Circle3d(frame, 1).ToBSplineCurve();
        return (curve, new(curve.DomainStart, curve.DomainEnd), Math.PI / 2);
    }

    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);
}
