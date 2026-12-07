using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepInstanceReaderTests
{
    [Test]
    [Arguments(30)]
    [Arguments(31)]
    [Arguments(32)]
    [Arguments(33)]
    [Arguments(34)]
    [Arguments(35)]
    public async Task Should_write_a_curve_replica_with_its_transformation_and_original_parameters(int sourceId)
    {
        var source = (StepCurveReplica)Reader(sourceId == 34 ? 120UL : null).ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var parent = writer.AddCurve(source.Parent);
        var id = writer.AddCurve(source);
        var exchange = ParseWrittenInstances(data);
        var entity = exchange.Entities[id];
        await Assert.That(entity.Name).IsEqualTo("CURVE_REPLICA");
        await Assert.That(entity.Parameters[1]).IsEqualTo(new StepParameter.Reference(parent));
        var operatorId = ((StepParameter.Reference)entity.Parameters[2]).Id;
        var operation = exchange.Entities[operatorId];
        await Assert.That(operation.Name).IsEqualTo("CARTESIAN_TRANSFORMATION_OPERATOR_3D");
        var reader = new StepGeometryReader(exchange);
        var restored = (StepCurveReplica)reader.ReadCurve(id);
        await Assert.That(restored.DomainStart).IsEqualTo(source.DomainStart);
        await Assert.That(restored.DomainEnd).IsEqualTo(source.DomainEnd);
        await Assert.That(restored.Parent.GetType()).IsEqualTo(source.Parent.GetType());
        await Assert.That(restored.Transform).IsEqualTo(reader.ReadTransformation(operatorId));

        var transform = restored.Transform;
        var writtenScale = operation.Parameters[5].AsNumber()!.Value;
        if (sourceId == 33)
        {
            // The legacy capture wrote this nested replica with the old basis from operator #23.
            await AssertTiltedReplicaTransform(transform);
            await Assert.That(writtenScale).IsEqualTo(1d);
            await AssertTiltedReplicaPoints(restored);
        }
        else
        {
            var rust = await ReadRust();
            await Compare([.. Coordinates(transform.Origin), .. Coordinates(transform.XAxis), .. Coordinates(transform.YAxis),
                .. Coordinates(transform.ZAxis), writtenScale], rust[$"written-replica-{sourceId}"], "written operator");
            await CompareReplicaPoints(restored, rust[$"written-curve-{sourceId}"], "written replica point");
        }

        if (sourceId != 35)
        {
        }
        else
        {
            await Assert.That(restored.EvaluateJet(1, SplineKnotSide.Left).FirstDerivative).IsEqualTo(new Vector3d(0, .5, 0));
            await Assert.That(restored.EvaluateJet(1, SplineKnotSide.Right).FirstDerivative).IsEqualTo(new Vector3d(1, 0, 0));
        }
    }

    [Test]
    [Arguments(40)]
    [Arguments(43)]
    public async Task Should_write_a_trimmed_replica_across_the_angular_seam(int sourceId)
    {
        var source = (StepTrimmedCurve)Reader(sourceId == 40 ? 120UL : null).ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddCurve(source);
        var restored = (StepTrimmedCurve)new StepGeometryReader(ParseWrittenInstances(data)).ReadCurve(id);
        await Assert.That(restored.Basis).IsTypeOf<StepCurveReplica>();
        await Assert.That(restored.Trim1.SequenceEqual(source.Trim1)).IsTrue();
        await Assert.That(restored.Trim2.SequenceEqual(source.Trim2)).IsTrue();
        await Assert.That(restored.Interval).IsEqualTo(source.Interval);
        await Compare([restored.DomainStart, restored.DomainEnd], [1.5 * Math.PI, 2.5 * Math.PI], "seam-crossing interval");
        var samples = (await ReadRust())[$"written-trimmed-replica-{sourceId}"];
        for (var i = 0; i < samples.Length; i += 4)
        {
            var t = Math.Clamp(samples[i], restored.DomainStart, restored.DomainEnd);
            await Compare(Coordinates(restored.Evaluate(t)), samples.AsSpan(i + 1, 3).ToArray(), "written replica trim point");
            await Compare(Coordinates(restored.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative),
                Coordinates(source.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative), "written replica trim tangent");
        }
    }

    [Test]
    public async Task Should_add_a_reflected_curve_replica_and_reuse_its_operator_and_parent()
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var transform = new Transform3d(new(2, 3, 4), new(0, 2, 0), new(2, 0, 0), new(0, 0, 2));
        var operation = writer.AddTransformation(transform);
        var source = new Circle3d(Frame3d.Identity, 3);
        var circle = writer.AddCurve(source);
        var id = writer.AddCurveReplica(source, transform);
        await Assert.That(writer.AddCurveReplica(source, transform)).IsEqualTo(id);
        var exchange = ParseWrittenInstances(data);
        var references = exchange.Entities[id].Parameters;
        await Assert.That(references[1]).IsEqualTo(new StepParameter.Reference(circle));
        await Assert.That(references[2]).IsEqualTo(new StepParameter.Reference(operation));
        var restored = (StepCurveReplica)new StepGeometryReader(exchange).ReadCurve(id);
        await Assert.That(restored.Transform).IsEqualTo(transform);
        await Assert.That(restored.Evaluate(0)).IsEqualTo(new Point3d(2, 9, 4));
        await Compare(Coordinates(restored.Evaluate(Math.PI / 2)), [8, 3, 4], "reflected circular replica");
        await Compare(Coordinates(restored.EvaluateJet(0, SplineKnotSide.Right).FirstDerivative), [6, 0, 0], "reflected tangent");
    }

    [Test]
    public async Task Should_refuse_transforms_that_cannot_round_trip_as_cartesian_operators()
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        Transform3d[] transforms =
        [
            new(default, new(2, 0, 0), new(0, 3, 0), new(0, 0, 2)),
            new(default, new(1, 0, 0), new(.6, .8, 0), new(0, 0, 1)),
            new(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 0)),
            Transform3d.FromRowVectorMatrix([1, 0, 0, .1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
        ];
        var source = new Circle3d(Frame3d.Identity, 3);
        foreach (var transform in transforms)
        {
            Action addOperator = () => writer.AddTransformation(transform);
            Action addReplica = () => writer.AddCurveReplica(source, transform);
            await Assert.That(addOperator).Throws<ArgumentException>();
            await Assert.That(addReplica).Throws<ArgumentException>();
        }
        await Assert.That(data.Count).IsEqualTo(0);
    }

    private static StepExchange ParseWrittenInstances(StepPart21Writer data) =>
        StepPart21.Parse(data.WriteFile("replicas.stp", "AUTOMOTIVE_DESIGN"));
}
