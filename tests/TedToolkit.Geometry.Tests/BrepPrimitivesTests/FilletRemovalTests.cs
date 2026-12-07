using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class FilletRemovalTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_remove_a_round_and_restore_the_sharp_edge(bool rotated, bool varying)
    {
        var frame = Frame3d.Identity;
        if (rotated)
            await Assert.That(Frame3d.TryCreate(new(13, -9, 25), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var box = BrepPrimitives.CreateBox(frame, 20, 20, 20);
        var midpoint = frame.ToWorld(new Point3d(10, 0, 20));
        var selected = new BrepEdgeId(Array.FindIndex(box.Edges.ToArray(), edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(midpoint).Length < 1e-8));
        Brep? rounded;
        var built = varying ? ExactRoundBuilder.TryRoundEdge(box, selected, 2, 3, out rounded) :
            ExactRoundBuilder.TryRoundEdges(box, [selected], 2, out rounded);
        await Assert.That(built).IsTrue();
        var body = rounded!;
        var fillet = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel));
        await Assert.That(fillet.Index).IsGreaterThanOrEqualTo(0);
        var reference = await SolidCoreReference.ReadObservations("fillet_removal", "TEDTOOLKIT_FILLET_REMOVAL_SOLIDCORE_REFERENCE");
        var mode = rotated ? "removal-exact" : "removal-default";
        await Assert.That(reference[$"{mode}-not-exact"].Single()).IsEqualTo(0d);
        if (!varying)
            await CheckBody(body, reference[$"{mode}-source"], reference[$"{mode}-source-vertices"], frame);

        await Assert.That(ExactRoundBuilder.TryRemoveRound(body, fillet, out var result, out var sharpEdge)).IsTrue();
        var sharpened = result!;
        var record = await CheckBody(sharpened, reference[mode], reference[$"{mode}-vertices"], frame);
        var sharp = sharpened.GetEdge(sharpEdge);
        var ends = new[] { frame.ToLocal(sharp.Curve.Evaluate(sharp.Interval.Min)), frame.ToLocal(sharp.Curve.Evaluate(sharp.Interval.Max)) };
        await Close(ends.Min(point => point.OffsetFrom(new(0, 0, 20)).Length), 0);
        await Close(ends.Min(point => point.OffsetFrom(new(20, 0, 20)).Length), 0);
        await Assert.That(sharpened.Faces.ToArray().Count(face => face.Loops.ToArray().Any(id =>
            sharpened.GetLoop(id).Edges.ToArray().Any(use => use.Edge == sharpEdge)))).IsEqualTo(2);
        var measured = BrepOperations.Measure(record, 1e-8);
        await Close(measured.SurfaceArea, 2400);
        await Close(measured.Volume, 8000);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01));
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var expected = reference[$"{mode}-mesh"];
        await Assert.That((observed.OpenEdges, observed.InvalidEdges, observed.Euler)).IsEqualTo((0, 0, 2));
        await Close(observed.Area, expected[5]);
        await Close(observed.Volume, expected[6]);

        var file = StepPartWriter.Write([new(record)]);
        var step = StepPart21.Parse(file.Text);
        var representation = step.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(step, context).ReadSolid(file.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        await Close(BrepOperations.Measure(restored, 1e-8).Volume, 8000);
        await Assert.That((body.Vertices.Length, body.Edges.Length, body.Faces.Length)).IsEqualTo((10, 15, 7));
    }

    [Test]
    public async Task Should_refuse_to_remove_a_rectangular_planar_face()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);
        await Assert.That(ExactRoundBuilder.TryRemoveRound(box, new(0), out var result, out _)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(box.IsManifoldSolid).IsTrue();
    }

    private static async Task<BrepRecord> CheckBody(Brep body, double[] expected, double[] vertices, Frame3d frame)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        double[] topology = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(topology.SequenceEqual(expected[..4])).IsTrue();
        var points = body.Vertices.ToArray();
        foreach (var coordinates in vertices.Chunk(3))
        {
            var point = frame.ToWorld(new Point3d(coordinates[0], coordinates[1], coordinates[2]));
            await Close(points.Min(vertex => vertex.Point.OffsetFrom(point).Length), 0);
        }
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var measured = BrepOperations.Measure(record, 1e-8);
        await Close(measured.SurfaceArea, expected[4]);
        await Close(measured.Volume, expected[5]);
        return record;
    }

    private static async Task Close(double value, double expected) =>
        await Assert.That(Math.Abs(value - expected)).IsLessThanOrEqualTo(2e-7);
}
