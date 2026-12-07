using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RationalChamferTests
{
    private const string Fixture = "native_rational_chamfer";
    private const string Reference = "TEDTOOLKIT_RATIONAL_CHAMFER_REFERENCE";

    [Test]
    [Arguments("equal")]
    [Arguments("unequal")]
    [Arguments("crossing")]
    public async Task Should_build_the_native_conic_chamfer_with_independent_normal_offsets(string name)
    {
        const double tolerance = 2e-5;
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "chamfer-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var values = native[name];
        var planeOffset = values[0];
        var cylinderOffset = values[1];
        var patches = new List<BSplineSurface>();

        foreach (var index in native["chamfer-ridge"])
        {
            var edge = new BrepEdgeId((int)index);
            var supports = body.GetRadialEdgeUses(edge).ToArray().Select(use => body.GetFace(use.Face)).ToArray();
            var (a, b) = supports[0].Plane is not null ? (planeOffset, cylinderOffset) : (cylinderOffset, planeOffset);
            await Assert.That(body.TryCreateExactRationalChamfer(edge, a, b, out var chamfer, tolerance)).IsTrue()
                .Because($"edge {index} with normal offsets {a}, {b}");
            await Assert.That(chamfer!.SpineClass).IsEqualTo(ExactRoundClass.Conic);
            await Assert.That(chamfer.Spine.Degree).IsEqualTo(2);
            await Assert.That(chamfer.Surface.DegreeV).IsEqualTo(1);
            await Assert.That(chamfer.Surface.DomainV.End).IsEqualTo(b);

            var rails = new[] { chamfer.CreateFirstRail(), chamfer.CreateSecondRail() };
            var reloaded = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(chamfer.ToBrep())))!;
            var restored = BrepConverter.ToKernel(reloaded, validateTopology: true);
            var surface = restored.GetFace(new(0)).Surface;
            patches.Add(surface);
            var first = new SurfaceProjector(supports[0].Surface);
            var second = new SurfaceProjector(supports[1].Surface);
            foreach (var fraction in new[] { .18, .49, .77 })
            {
                var (u0, u1) = surface.DomainU;
                var u = double.Lerp(u0, u1, fraction);
                var center = chamfer.Spine.Evaluate(u);
                var p = rails[0].Evaluate(u);
                var q = rails[1].Evaluate(u);
                await Assert.That(p.OffsetFrom(center).Length).IsEqualTo(a).Within(1e-9);
                await Assert.That(q.OffsetFrom(center).Length).IsEqualTo(b).Within(1e-9);
                await Assert.That(first.TryProject(p, out _, tolerance)).IsTrue();
                await Assert.That(second.TryProject(q, out _, tolerance)).IsTrue();
                var chord = q.OffsetFrom(p);
                var middle = surface.Evaluate(u, .4 * b).OffsetFrom(p);
                await Assert.That(chord.Cross(middle).Length).IsLessThan(1e-9);
                await Assert.That(middle.Dot(chord)).IsGreaterThan(0);
                await Assert.That(middle.Length).IsLessThan(chord.Length);
            }

            var mesh = BrepTessellator.TessellateAll(reloaded, new BrepTessellationOptions(.04) { RefineSurfaceInterior = true });
            var measured = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
            await Assert.That(measured.InvalidEdges).IsEqualTo(0);
            await Assert.That(measured.Euler).IsEqualTo(1);
        }

        var projectors = patches.Select(surface => new SurfaceProjector(surface)).ToArray();
        foreach (var sample in values[2..].Chunk(3))
        {
            var point = new Point3d(sample[0], sample[1], sample[2]);
            await Assert.That(projectors.Any(projector => projector.TryProject(point, out _, 2e-6))).IsTrue().Because(point.ToString());
        }
    }

    [Test]
    [Arguments("equal", false)]
    [Arguments("unequal", false)]
    [Arguments("unequal", true)]
    public async Task Should_insert_the_native_conic_chamfer_around_the_complete_rim(string name, bool cylinderFirst)
    {
        const double tolerance = 2e-5;
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "chamfer-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var rim = Array.ConvertAll(native["chamfer-ridge"], index => new BrepEdgeId((int)index));
        var first = body.GetRadialEdgeUses(rim[0]).ToArray().Single(use => (body.GetFace(use.Face).Plane is null) == cylinderFirst).Face;
        var values = native[name];
        var (a, b) = cylinderFirst ? (values[1], values[0]) : (values[0], values[1]);
        Array.Reverse(rim);
        await Assert.That(ExactRoundBuilder.TryInsertExactConicChamferRim(body, rim.AsSpan(0, 1), first, a, b, out _, tolerance)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryInsertExactConicChamferRim(body, rim, first, a, b, out var chamfered, tolerance)).IsTrue();

        var expected = native[$"{name}-inserted"];
        var record = BrepConverter.ToRecordWithRadialUses(chamfered!);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var rebuilt = BrepConverter.ToKernel(reopened, validateTopology: true);
        await Assert.That(rebuilt.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(rebuilt.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(rebuilt.IsManifoldSolid).IsEqualTo(expected[4] == 1);
        await Assert.That(Enumerable.Range(0, rebuilt.Edges.Length).Count(i => rebuilt.GetRadialEdgeUses(new(i)).Length != 2))
            .IsEqualTo((int)expected[3]);
        var validation = rebuilt.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));

        var measures = BrepOperations.Measure(reopened, relativeTolerance: 1e-7);
        await Assert.That(measures.Volume).IsEqualTo(expected[5]).Within(0.003);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[6]).Within(0.003);
        var mesh = BrepTessellator.TessellateAll(reopened, new BrepTessellationOptions(.1, maximumEdgeLength: 4)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 2048,
        });
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_the_offset_pair_that_leaves_the_native_chamfer_open()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "chamfer-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var rim = Array.ConvertAll(native["chamfer-ridge"], index => new BrepEdgeId((int)index));
        var plane = body.GetRadialEdgeUses(rim[0]).ToArray().Single(use => body.GetFace(use.Face).Plane is not null).Face;
        var values = native["crossing"];
        var result = native["crossing-inserted"];
        await Assert.That(result[3]).IsGreaterThan(0);
        await Assert.That(result[4]).IsEqualTo(0);
        await Assert.That(ExactRoundBuilder.TryInsertExactConicChamferRim(body, rim, plane, values[0], values[1], out var invalid, 2e-5))
            .IsFalse();
        await Assert.That(invalid).IsNull();
    }
}
