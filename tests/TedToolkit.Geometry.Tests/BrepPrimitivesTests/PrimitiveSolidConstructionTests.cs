using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PrimitiveSolidConstructionTests
{
    /// <summary>Checks a square pyramid's native census, vertex placement, measures, and closed mesh.</summary>
    [Test]
    [Arguments(false, 2d, 3d, "pyramid")]
    [Arguments(true, 5d, 20d, "pyramid-moved")]
    public async Task Should_construct_a_square_pyramid_from_its_base_frame(bool moved, double length, double height, string key)
    {
        var frame = moved ? Frame3d.Identity.Translate(new(5, -3, 2)) : Frame3d.Identity;
        var record = BrepOperations.CreatePyramid(frame, length, height);
        var native = (await Reference())[key];
        var body = await CheckRecord(record, native);
        for (var i = 0; i < record.Vertices.Length; i++)
        {
            var point = body.Vertices[i].Point;
            await Assert.That(Enumerable.Range(0, record.Vertices.Length).Any(j =>
                AdvancedSplineGeometryParityTests.ReadPoint(native, 5 + 3 * j).OffsetFrom(point).Length < 2e-12)).IsTrue();
        }
        var measured = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[3]).Within(1e-8);
        await Assert.That(measured.Volume).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(measured.Volume).IsEqualTo(length * length * height / 3).Within(1e-8);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(Math.Abs(mesh.Volume)).IsEqualTo(native[4]).Within(1e-8);
    }

    /// <summary>Checks the portable cap trim directions and sampled lifts on a four-patch sphere.</summary>
    [Test]
    [Arguments(false, 1e-5, "sphere-default")]
    [Arguments(true, 2e-7, "sphere-tight")]
    public async Task Should_keep_cap_trims_in_edge_parameters_after_a_portable_sphere_round_trip(
        bool moved, double tolerance, string key)
    {
        const double radius = 3;
        var frame = moved ? Frame3d.Identity.Translate(new(1, -2, .5)) : Frame3d.Identity;
        var record = BrepOperations.CreateSphereWithoutPoles(frame, radius, tolerance);
        var native = (await Reference())[key];
        var body = await CheckRecord(record, native);
        await Assert.That(body.Tolerance).IsEqualTo(tolerance);
        for (var faceIndex = 0; faceIndex < body.Faces.Length; faceIndex++)
        {
            var face = body.Faces[faceIndex];
            var loop = body.GetLoop(face.Loops[0]);
            for (var trimIndex = 0; trimIndex < loop.TrimCount; trimIndex++)
            {
                var trim = loop.GetTrim(trimIndex);
                await Assert.That(trim.SingularVertex.HasValue).IsFalse();
                var edge = body.GetEdge(trim.Edge!.Value);
                await Assert.That(trim.ParameterCurve.DomainStart).IsEqualTo(edge.Interval.Min);
                await Assert.That(trim.ParameterCurve.DomainEnd).IsEqualTo(edge.Interval.Max);
                for (var sample = 0; sample <= 16; sample++)
                {
                    var t = edge.Interval.Evaluate(sample / 16d);
                    var uv = trim.ParameterCurve.Evaluate(t);
                    var point = edge.Curve.Evaluate(t);
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
                    await Assert.That(point.OffsetFrom(frame.Origin).Length).IsEqualTo(radius).Within(2e-12);
                }
            }
        }
        var measures = BrepOperations.Measure(record, 2e-6);
        var idealArea = 4 * Math.PI * radius * radius;
        var idealVolume = idealArea * radius / 3;
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[3]).Within(.002);
        await Assert.That(measures.Volume).IsEqualTo(native[4]).Within(.002);
        await Assert.That(measures.SurfaceArea).IsEqualTo(idealArea).Within(.002);
        await Assert.That(measures.Volume).IsEqualTo(idealVolume).Within(.002);

        var options = new BrepTessellationOptions(.012, maximumEdgeLength: .35) { RefineSurfaceInterior = true };
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, options));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(Math.Abs(mesh.Volume)).IsEqualTo(native[4]).Within(1.5);
    }

    /// <summary>Checks invalid dimensions and the explicit sphere construction tolerance.</summary>
    [Test]
    public async Task Should_refuse_invalid_primitive_dimensions()
    {
        var native = (await Reference())["refusals"];
        await Assert.That(native.SequenceEqual(new[] { 1d, 1, 1, 1, 1 })).IsTrue();
        await Assert.That(() => BrepOperations.CreatePyramid(default, 0, 3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreatePyramid(default, 2, -3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateSphereWithoutPoles(default, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateSphereWithoutPoles(default, 3, 1e-12)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateSphereWithoutPoles(default, 3, double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task<Brep> CheckRecord(BrepRecord record, double[] native)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.GetRadialEdgeUses(new(i)).Length).IsEqualTo(2);
        return body;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("primitive_solids", "TEDTOOLKIT_PRIMITIVE_SOLIDS_REFERENCE");
}
