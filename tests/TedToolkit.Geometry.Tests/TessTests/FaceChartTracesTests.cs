using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class FaceChartTracesTests
{
    [Test]
    [Arguments("convex")]
    [Arguments("reflex")]
    [Arguments("invalid-metric")]
    [Arguments("one-hole")]
    [Arguments("head-on")]
    [Arguments("crossing")]
    [Arguments("offset-unsnapped")]
    [Arguments("offset-snapped")]
    [Arguments("prior-stop")]
    public async Task Should_match_native_trace_order_spans_and_stop_owners(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("trimmed_face_traces", "TEDTOOLKIT_TRIMMED_FACE_TRACES_REFERENCE");
        var row = observations[name];
        var index = 0;
        var scale = new Vector2d(Next(), Next());
        var snap = Next();
        var boundarySize = ReadIndex();
        var boundary = new List<Point2d>(boundarySize);
        for (var i = 0; i < boundarySize; i++)
            boundary.Add(new(Next(), Next()));
        var loops = new int[ReadIndex()][];
        for (var i = 0; i < loops.Length; i++)
            loops[i] = Enumerable.Range(ReadIndex(), ReadIndex()).ToArray();

        var actual = FaceChartTraces.FromBoundary(boundary, loops, scale, snap);

        await Assert.That(actual.Length).IsEqualTo(ReadIndex());
        for (var i = 0; i < actual.Length; i++)
        {
            var trace = actual[i];
            var span = trace.Span;
            var axis = ReadIndex() == 0 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            await Assert.That(span.Axis).IsEqualTo(axis);
            await Assert.That(span.At).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(span.From).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(span.To).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(trace.Source).IsEqualTo(ReadIndex());
            await Assert.That(trace.Start.X).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(trace.Start.Y).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(trace.End.X).IsEqualTo(Next()).Within(2e-13);
            await Assert.That(trace.End.Y).IsEqualTo(Next()).Within(2e-13);
            var kind = trace.Termination.Kind;
            var first = trace.Termination.FirstIndex;
            await Assert.That((int)kind).IsEqualTo(ReadIndex());
            await Assert.That(first).IsEqualTo(ReadIndex());
            await Assert.That(trace.Termination.SecondIndex).IsEqualTo(ReadIndex());
            await Assert.That(span.To).IsGreaterThan(span.From);

            if (kind == FaceChartTraces.StopKind.HeadOn)
            {
                var other = actual[first];
                await Assert.That(other.Termination).IsEqualTo(new FaceChartTraces.TraceEnd(kind, i));
                var separation = trace.End.OffsetFrom(other.End);
                var metricDistance = double.Hypot(separation.X * scale.X, separation.Y * scale.Y);
                await Assert.That(metricDistance).IsLessThanOrEqualTo(snap + 2e-13);
            }
            if (kind == FaceChartTraces.StopKind.Trace)
            {
                var other = actual[first].Span;
                var coordinate = other.Axis == SurfaceParameterAxis.U ? trace.End.X : trace.End.Y;
                await Assert.That(coordinate).IsEqualTo(other.At).Within(2e-13);
                await Assert.That(span.At).IsGreaterThanOrEqualTo(other.From - 2e-13);
                await Assert.That(span.At).IsLessThanOrEqualTo(other.To + 2e-13);
            }
        }
        await Assert.That(index).IsEqualTo(row.Length);

        int ReadIndex() => (int)Next();
        double Next() => row[index++];
    }

    [Test]
    public async Task Should_place_interior_vertices_on_the_generated_trim_lines()
    {
        var record = SurfaceChartRefinementTests.LatticeSheet();
        var settings = new BrepTessellationOptions(.02, maximumEdgeLength: 1) { UseStructuredFaceGrids = true };

        var mesh = BrepTessellator.TessellateAll(record, settings);

        var boundary = mesh.EdgeVertices.SelectMany(samples => samples).ToHashSet();
        var interior = mesh.Vertices.Where((_, index) => !boundary.Contains(index)).ToArray();
        await Assert.That(interior.Any(p => Math.Abs(p.X - 4) < 1e-10 && p.Y < 3)).IsTrue();
        await Assert.That(interior.Any(p => Math.Abs(p.Y - 6) < 1e-10 && p.X > 7)).IsTrue();
        await Assert.That(HollowCylinderTests.MeasureMesh(mesh).Area).IsEqualTo(96).Within(1e-10);
    }
}
