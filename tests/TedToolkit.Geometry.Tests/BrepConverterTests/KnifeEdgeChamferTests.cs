using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class KnifeEdgeChamferTests
{
    private const string Fixture = "knife_chamfer";
    private const string Reference = "TEDTOOLKIT_KNIFE_CHAMFER_REFERENCE";

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_measure_the_native_empty_part_distance_with_one_or_two_cylindrical_wall_faces(bool split)
    {
        var name = split ? "split-tip" : "tip";
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native[$"{name}-ridge"].Single());
        await Assert.That(body.TryGetKnifeEdgeChamferLimit(edge, out var limit)).IsTrue();
        await Assert.That(limit.EmptyAtDistance).IsEqualTo(native["limits"][split ? 1 : 0]).Within(1e-8);
        await Assert.That(limit.SuggestedDistance).IsEqualTo(native["empty"][1]).Within(1e-8);
        var twoPlanes = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).First(id =>
            body.GetRadialEdgeUses(id).ToArray().All(use => body.GetFace(use.Face).Plane is not null));
        await Assert.That(body.TryGetKnifeEdgeChamferLimit(twoPlanes, out _)).IsFalse();
    }

    [Test]
    [Arguments("small", false)]
    [Arguments("ordinary", true)]
    [Arguments("deep", false)]
    [Arguments("overflow", false)]
    [Arguments("retry", false)]
    public async Task Should_retain_the_native_material_and_a_closed_mesh_for_the_knife_chord(string name, bool transformed)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "tip-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var frame = Frame3d.Identity;
        if (transformed)
        {
            await Assert.That(Frame3d.TryCreate(new(3, -5, 2), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        var edge = new BrepEdgeId((int)native["tip-ridge"].Single());
        var values = native[name];
        var distance = values[0];
        await Assert.That(body.TryCreateKnifeEdgeChamferSurface(edge, distance, out var preview)).IsTrue();
        var surface = preview!;
        var u = double.Lerp(surface.DomainU.Start, surface.DomainU.End, .5);
        var a = surface.Evaluate(u, 0);
        var b = surface.Evaluate(u, 1);
        var c = surface.Evaluate(u, .4);
        var chord = b.OffsetFrom(a);
        await Assert.That(c.OffsetFrom(a.Along(chord, .4)).Length).IsLessThan(1e-9);
        var localA = frame.ToLocal(a);
        var localB = frame.ToLocal(b);
        await Assert.That(localA.Y).IsEqualTo(0d).Within(1e-8);
        var sourceMid = body.GetEdge(edge).Curve.Evaluate(body.GetEdge(edge).Interval.Midpoint);
        var tip = frame.ToLocal(sourceMid);
        var center = localA.Along(new Vector3d(0, -1, 0), distance);
        await Assert.That(localB.OffsetFrom(center).Length).IsEqualTo(distance).Within(1e-8);
        await Assert.That(localA.X).IsLessThan(tip.X);
        var normal = chord.Cross(surface.Evaluate(surface.DomainU.End, 0).OffsetFrom(a));
        await Assert.That(normal.TryNormalizeDirection(out var unit)).IsTrue();
        foreach (var sample in values[1..].Chunk(3))
        {
            var point = Transform3d.FromFrame(frame).Transform(new Point3d(sample[0], sample[1], sample[2]));
            await Assert.That(Math.Abs(point.OffsetFrom(a).Dot(unit))).IsLessThan(2e-6);
        }

        await Assert.That(body.TryInsertKnifeEdgeChamfer(edge, distance, out var result)).IsTrue().Because(name);
        var json = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result!));
        var record = JsonSerializer.Deserialize<BrepRecord>(json)!;
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = native[$"{name}-inserted"];
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await Assert.That(rebuilt.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(rebuilt.Vertices.Length).IsEqualTo((int)expected[2]);
        var validation = rebuilt.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));
        var measures = BrepOperations.Measure(record, relativeTolerance: 1e-9);
        await Assert.That(measures.Volume).IsEqualTo(native[$"{name}-volume"][0]).Within(name == "retry" ? 3e-9 : 2e-5);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[6]).Within(1e-4);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.04) { RefineSurfaceInterior = true });
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_native_non_equal_sizes_and_an_empty_result()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "tip-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["tip-ridge"].Single());
        var first = body.GetRadialEdgeUses(edge)[0].Face;
        ChamferSize[] sizes = [ChamferSize.FromSetbacks(2, 3), ChamferSize.FromDistanceAndAngle(2, .5), ChamferSize.FromChord(2)];
        foreach (var (size, accepted) in sizes.Zip(native["other-sizes"]))
            await Assert.That(body.TryPrepareChamfer(edge, first, size, out _)).IsEqualTo(accepted == 1);
        await Assert.That(body.TryPrepareChamfer(edge, first, ChamferSize.FromSetbacks(2, 2), out var prepared)).IsTrue();
        await Assert.That(prepared.Definition).IsNull();
        await Assert.That(body.TryFindKnifeEdgeChamferOverflow(edge, native["empty"][0], out var overflow)).IsTrue();
        await Assert.That(overflow.BodyLimit).IsNotNull();
        await Assert.That(overflow.SuggestedDistance.GetValueOrDefault()).IsEqualTo(native["empty"][1]).Within(1e-8);
        await Assert.That(body.TryInsertKnifeEdgeChamfer(edge, native["empty"][0], out var empty)).IsFalse();
        await Assert.That(empty).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }
}
