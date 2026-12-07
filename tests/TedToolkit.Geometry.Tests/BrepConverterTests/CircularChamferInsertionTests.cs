using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CircularChamferInsertionTests
{
    private const string Fixture = "native_circular_chamfer";
    private const string Reference = "TEDTOOLKIT_CIRCULAR_CHAMFER_REFERENCE";
    private const double Tolerance = 2e-5;

    [Test]
    [Arguments("cylinder", "equal", false)]
    [Arguments("cylinder", "unequal", false)]
    [Arguments("cylinder", "angle", true)]
    [Arguments("cylinder", "chord", false)]
    [Arguments("hollow-inner", "inner", false)]
    [Arguments("concave-boss", "boss", false)]
    [Arguments("frustum", "frustum", false)]
    public async Task Should_insert_and_exchange_the_dimensioned_chamfer_around_a_native_circular_rim(
        string shape, string name, bool transformed)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{shape}-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var values = native[name];
        var expected = native[$"{name}-inserted"];
        var edge = new BrepEdgeId((int)native[$"{shape}-ridge"].Single());
        var support = new BrepFaceId((int)values[0]);
        var size = name switch
        {
            "equal" => ChamferSize.FromSetbacks(.75, .75),
            "unequal" => ChamferSize.FromSetbacks(.65, 1.25),
            "angle" => ChamferSize.FromDistanceAndAngle(.75, 1),
            "chord" => ChamferSize.FromChord(1.1),
            "inner" => ChamferSize.FromSetbacks(.75, .6),
            "boss" => ChamferSize.FromSetbacks(.9, .65),
            _ => ChamferSize.FromChord(.9),
        };
        var frame = Frame3d.Identity;
        if (transformed)
        {
            await Assert.That(Frame3d.TryCreate(new(8, 7, -2), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        await Assert.That(body.TryPrepareChamfer(edge, support, size, out var preparation)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, support, size, out var result, out var face, Tolerance))
            .IsTrue().Because(name);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(result!)))!;
        var reopened = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reopened.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(reopened.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(reopened.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        await Assert.That(Enumerable.Range(0, reopened.Edges.Length).Count(i => reopened.GetRadialEdgeUses(new(i)).Length != 2))
            .IsEqualTo((int)expected[3]);
        var validity = reopened.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));

        var measures = BrepOperations.Measure(record, relativeTolerance: 1e-8);
        await Assert.That(measures.Volume).IsEqualTo(expected[5]).Within(5e-4);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[6]).Within(5e-4);
        var inserted = reopened.GetFace(face);
        var definition = inserted.ProceduralBlend!.Definition;
        await Assert.That(definition).IsTypeOf<ChamferSurface3d>();
        await Assert.That(((ChamferSurface3d)definition).Sizes).IsEqualTo(preparation.Definition!);
        var projector = new SurfaceProjector(inserted.Surface);
        foreach (var sample in values[2..].Chunk(3))
        {
            var point = Transform3d.FromFrame(frame).Transform(new Point3d(sample[0], sample[1], sample[2]));
            await Assert.That(projector.TryProject(point, out _, Tolerance)).IsTrue().Because(point.ToString());
        }
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.05) { RefineSurfaceInterior = true });
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(shape == "hollow-inner" ? 0 : 2);
    }

    [Test]
    public async Task Should_refuse_the_fold_that_consumes_the_cylinder_radius()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "cylinder-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["cylinder-ridge"].Single());
        var reference = native["fold"];
        await Assert.That(reference[1]).IsEqualTo(0d);
        var first = new BrepFaceId((int)reference[0]);
        var size = ChamferSize.FromSetbacks(3.5, .8);
        await Assert.That(body.TryFindCircularChamferOffsetFold(edge, first, size, out var fold)).IsTrue();
        await Assert.That(fold.Support).IsNotEqualTo(first);
        await Assert.That(fold.RequestedOffset).IsEqualTo(3.5).Within(1e-8);
        await Assert.That(fold.CollapseOffset).IsEqualTo(3d).Within(1e-8);
        await Assert.That(fold.SuggestedScale).IsEqualTo(reference[2]).Within(1e-8);
        await Assert.That(ExactRoundBuilder.TryInsertCircularChamfer(body, edge, first, size,
            out var result, out _, Tolerance)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }
}
