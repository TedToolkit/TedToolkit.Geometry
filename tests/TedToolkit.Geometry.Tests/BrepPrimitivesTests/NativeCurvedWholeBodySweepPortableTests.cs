using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class NativeCurvedWholeBodySweepPortableTests
{
    [Test]
    [Arguments("bowl-sheet")]
    [Arguments("bowl-holed")]
    [Arguments("bowl-remapped")]
    public async Task Should_export_the_pinned_curved_sweep_in_canonical_order(string name)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("whole_body_sweep_curved_inputs",
            "TEDTOOLKIT_WHOLE_BODY_SWEEP_CURVED_INPUTS_REFERENCE", name);
        var sheet = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source), validateTopology: true);
        var displacement = observations[$"{name}-body"];
        await Assert.That(sheet.TrySweepBody(new(displacement[0], displacement[1], displacement[2]), out var result)).IsTrue();
        var body = result!;
        await Assert.That(body.Edges.Length).IsEqualTo((int)observations[$"{name}-runtime-edges"][0]);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full, BrepToleranceScope.Body).IsValid).IsTrue();

        var (record, _) = BrepConverter.ToRecordWithOrder(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        int[] counts = [record.Faces.Length, record.Edges.Length, record.Vertices.Length, record.Shells.Length, record.Regions.Length];
        await Assert.That(counts.SequenceEqual(observations[$"{name}-portable"].Select(value => (int)value))).IsTrue();

        var expectedVertices = observations[$"{name}-record-vertices"];
        for (var index = 0; index < record.Vertices.Length; index++)
        {
            var point = record.Vertices[index].Point;
            var at = index * 4;
            Point3d expected = new(expectedVertices[at], expectedVertices[at + 1], expectedVertices[at + 2]);
            await Assert.That(new Point3d(point.X, point.Y, point.Z).OffsetFrom(expected).Length).IsLessThanOrEqualTo(3e-12);
            await Assert.That(Math.Abs(record.Vertices[index].Tolerance - expectedVertices[at + 3])).IsLessThanOrEqualTo(2e-12);
        }

        var carriers = observations[$"{name}-record-carriers"];
        var offset = 0;
        foreach (var edge in record.Edges)
        {
            await Assert.That(Math.Abs(edge.Start - carriers[offset++])).IsLessThanOrEqualTo(2e-12);
            await Assert.That(Math.Abs(edge.End - carriers[offset++])).IsLessThanOrEqualTo(2e-12);
            await Assert.That(edge.Tolerance).IsEqualTo(carriers[offset++]);
            await Assert.That(edge.Curve is SplineCurveRecord).IsTrue();
            var knots = ((SplineCurveRecord)edge.Curve).Knots;
            await Assert.That(knots.Length).IsEqualTo((int)carriers[offset++]);
            foreach (var knot in knots)
                await Assert.That(Math.Abs(knot - carriers[offset++])).IsLessThanOrEqualTo(2e-12);
        }

        var radial = new List<int>();
        foreach (var edge in record.Edges)
        {
            var uses = edge.Uses.GetValueOrDefault();
            radial.AddRange([edge.StartVertex!.Value, edge.EndVertex!.Value, uses.Length]);
            foreach (var use in uses)
                radial.AddRange([use.Face, use.LoopIndex, use.TrimIndex, use.IsUpper ? 1 : 0]);
        }
        var loops = new List<int>();
        foreach (var face in record.Faces)
        {
            loops.Add(face.Loops.Length);
            foreach (var loop in face.Loops)
            {
                var trims = record.Loops[loop].Trims;
                loops.Add(trims.Length);
                foreach (var trim in trims)
                    loops.AddRange([trim.Edge!.Value, trim.IsReversed ? 1 : 0]);
            }
        }
        var shells = new List<int>();
        foreach (var shell in record.Shells)
        {
            shells.Add(shell.Faces.Length);
            foreach (var face in shell.Faces)
                shells.AddRange([face.Face, face.IsReversed ? 1 : 0]);
        }
        await Assert.That(radial.SequenceEqual(observations[$"{name}-record-radial"].Select(value => (int)value))).IsTrue();
        await Assert.That(loops.SequenceEqual(observations[$"{name}-record-loops"].Select(value => (int)value))).IsTrue();
        await Assert.That(shells.SequenceEqual(observations[$"{name}-record-shell"].Select(value => (int)value))).IsTrue();
    }
}
