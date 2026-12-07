using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class KnifeEdgeChamferOverflowTests
{
    private const string Fixture = "knife_chamfer_dimple";
    private const string Reference = "TEDTOOLKIT_KNIFE_CHAMFER_DIMPLE_REFERENCE";

    [Test]
    public async Task Should_size_the_empty_dimpled_part_from_the_boundary_reached_by_the_cylindrical_rail()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "dimple-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["dimple-ridge"].Single());
        await Assert.That(body.TryGetKnifeEdgeChamferLimit(edge, out _)).IsFalse();
        await Assert.That(body.TryFindKnifeEdgeChamferOverflow(edge, native["dimple-overflow"][0], out _)).IsFalse();
        var refusal = native["dimple-refused"];
        await Assert.That(body.TryFindKnifeEdgeChamferOverflow(edge, refusal[0], out var overflow)).IsTrue();
        await Assert.That(overflow.BodyLimit).IsNull();
        await Assert.That(overflow.SuggestedDistance.GetValueOrDefault()).IsEqualTo(refusal[1]).Within(1e-8);
        var face = overflow.LimitingFace!.Value;
        await Assert.That(body.GetFace(face).SurfaceLabel).IsTypeOf<CylinderFaceLabel>();
        var boundary = body.GetEdge(overflow.LimitingBoundary!.Value);
        var witness = boundary.Curve.Evaluate(boundary.Interval.Midpoint);
        await Assert.That(witness.Y).IsEqualTo(-21d).Within(1e-8);
        await Assert.That(body.TryInsertKnifeEdgeChamfer(edge, refusal[0], out var rejected)).IsFalse();
        await Assert.That(rejected).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    [Test]
    [Arguments("dimple-small")]
    [Arguments("dimple-retry")]
    [Arguments("dimple-partial")]
    [Arguments("dimple-overflow")]
    public async Task Should_keep_or_remove_the_spherical_dimple_where_the_native_chord_clips_the_body(string name)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "dimple-source");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["dimple-ridge"].Single());
        var parameters = native[name];
        await Assert.That(source.TryInsertKnifeEdgeChamfer(edge, parameters[0], out var result)).IsTrue().Because(name);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result!)))!;
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var counts = native[$"{name}-inserted"];
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(restored.Faces.Length).IsEqualTo((int)counts[0]);
        await Assert.That(restored.Edges.Length).IsEqualTo((int)counts[1]);
        await Assert.That(restored.Vertices.Length).IsEqualTo((int)counts[2]);
        await Assert.That(restored.Faces.ToArray().Count(face => face.SurfaceLabel is SphereFaceLabel)).IsEqualTo((int)parameters[2]);
        var validity = restored.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        var measured = BrepOperations.Measure(record, relativeTolerance: 1e-8);
        await Assert.That(measured.Volume).IsEqualTo(parameters[1]).Within(2e-4);
        await Assert.That(measured.SurfaceArea).IsEqualTo(counts[6]).Within(2e-4);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.08) { RefineSurfaceInterior = true });
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_split_the_dimpled_part_when_the_planar_cutter_has_a_much_larger_domain_than_its_retained_trim()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "dimple-source");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["dimple-ridge"].Single());
        var small = native["dimple-small"];
        await Assert.That(source.TryCreateKnifeEdgeChamferSurface(edge, small[0], out var chord)).IsTrue();
        var origin = chord!.Evaluate(chord.DomainU.Start, 0);
        var along = chord.Evaluate(chord.DomainU.End, 0).OffsetFrom(origin);
        var across = chord.Evaluate(chord.DomainU.Start, 1).OffsetFrom(origin);
        await Assert.That(along.TryNormalizeDirection(out var u)).IsTrue();
        await Assert.That(across.TryNormalizeDirection(out var v)).IsTrue();
        var halves = source.SplitBody(new PlanarSurface3d(origin, u, v), new(-500, -500, 500, 500));
        await Assert.That(halves.HasValue).IsTrue();
        var (negative, positive) = halves!.Value;
        await Assert.That(negative.IsManifoldSolid).IsTrue();
        await Assert.That(positive.IsManifoldSolid).IsTrue();
        var left = negative.GetVolume(relativeTolerance: 1e-8);
        var right = positive.GetVolume(relativeTolerance: 1e-8);
        await Assert.That(Math.Max(left, right)).IsEqualTo(small[1]).Within(2e-4);
        await Assert.That(left + right).IsEqualTo(source.GetVolume(relativeTolerance: 1e-8)).Within(2e-4);
    }
}
