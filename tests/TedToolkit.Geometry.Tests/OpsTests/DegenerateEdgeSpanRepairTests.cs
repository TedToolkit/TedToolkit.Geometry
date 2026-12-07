using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class DegenerateEdgeSpanRepairTests
{
    /// <summary>Compares certified cuts, refusals and resulting parameter intervals with the pinned kernel.</summary>
    [Test]
    [Arguments("repair")]
    [Arguments("movement")]
    [Arguments("partial")]
    [Arguments("endpoint")]
    [Arguments("support")]
    [Arguments("weighted")]
    [Arguments("varying-weights")]
    public async Task Should_match_the_native_span_cut_and_refusal_conditions(string scenario)
    {
        var native = (await ReadReference())[scenario];
        var source = MakeRecord(scenario, out var id);
        var kernel = BrepConverter.ToKernel(source, validateTopology: true);
        var result = kernel.CutDegenerateEdgeSpans();
        await Assert.That(result.Cuts.Count).IsEqualTo((int)native[0]).Because(scenario);
        await Assert.That(result.Refusals.Count).IsEqualTo(native[1] == 0 ? 0 : 1).Because(scenario);
        if (result.Refusals.Count != 0)
        {
            var refusal = result.Refusals[0];
            await Assert.That(refusal.Edge).IsEqualTo(id);
            await Assert.That((int)refusal.Kind + 1).IsEqualTo((int)native[1]);
            if (refusal.Kind == BrepDegenerateSpanRefusalKind.Movement)
                await Assert.That(refusal.Bound!.Value).IsEqualTo(native[3]).Within(1e-11);
        }

        var original = kernel.GetEdge(id);
        var retained = result.Body.GetEdge(id);
        await Assert.That(retained.Tolerance).IsEqualTo(original.Tolerance);
        await Assert.That(retained.Interval.Length).IsEqualTo(native[4]).Within(1e-10);
        var knots = retained.Curve switch
        {
            BSplineCurve spline => spline.Knots.Length,
            HomogeneousBSplineCurve spline => spline.Knots.Length,
            _ => throw new InvalidOperationException("The tested edge must retain a spline."),
        };
        await Assert.That(knots).IsEqualTo((int)native[5]);
        if (result.Cuts.Count == 0)
        {
            await Assert.That(ReferenceEquals(kernel, result.Body)).IsTrue();
            return;
        }

        var cut = result.Cuts[0];
        await Assert.That(cut.Edge).IsEqualTo(id);
        await Assert.That(cut.SpanCount).IsEqualTo(1);
        await Assert.That(cut.MovementBound).IsEqualTo(native[2]).Within(1e-11);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(kernel.Vertices.ToArray()).IsEquivalentTo(result.Body.Vertices.ToArray());
        foreach (var use in result.Body.GetRadialEdgeUses(id).ToArray())
        {
            var trim = result.Body.GetLoop(result.Body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            await Assert.That(trim.ParameterCurve.DomainStart).IsEqualTo(retained.Interval.Min);
            await Assert.That(trim.ParameterCurve.DomainEnd).IsEqualTo(retained.Interval.Max);
        }
    }

    /// <summary>Publishes a certified candidate when it improves full validation and preserves the original when no edit is needed.</summary>
    [Test]
    public async Task Should_match_the_native_operation_gate_and_round_trip_the_repaired_record()
    {
        var native = await ReadReference();
        var source = MakeRecord("repair", out var edge);
        var result = BrepOperations.HealDegenerateEdgeSpans(source);
        var expected = native["ops"];
        await Assert.That(result.Status == BrepDegenerateSpanRepairStatus.Repaired).IsEqualTo(expected[0] != 0)
            .Because(string.Join(", ", result.After?.Findings ?? []));
        await Assert.That(result.Cuts.Count).IsEqualTo((int)expected[1]);
        await Assert.That(result.Before!.IsValid).IsEqualTo(expected[2] != 0);
        await Assert.That(result.After!.IsValid).IsEqualTo(expected[3] != 0);
        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)expected[4]);
        await Assert.That(source.Edges[edge.Index].End).IsEqualTo(3);
        await Assert.That(result.Body.Edges[edge.Index].End).IsEqualTo(2);
        BrepConverter.ValidateRecord(result.Body);
        var restored = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(1000).Within(1e-7);
        await Assert.That(restored.IsManifoldSolid).IsTrue();

        var intact = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var clean = BrepOperations.HealDegenerateEdgeSpans(intact);
        var expectedClean = native["clean"];
        await Assert.That(clean.Status == BrepDegenerateSpanRepairStatus.Repaired).IsEqualTo(expectedClean[0] != 0);
        await Assert.That(clean.Before is not null).IsEqualTo(expectedClean[1] != 0);
        await Assert.That(clean.Cuts.Count).IsEqualTo((int)expectedClean[2]);
        await Assert.That(ReferenceEquals(clean.Body, intact)).IsTrue();
    }

    /// <summary>Retains the original when a certified cut leaves the same complete validation failures.</summary>
    [Test]
    public async Task Should_keep_the_input_when_a_validation_preflight_failure_remains()
    {
        var record = MakeRecord("repair", out var edge);
        var vertex = record.Edges[edge.Index].StartVertex!.Value;
        record = record with { Vertices = record.Vertices.SetItem(vertex, record.Vertices[vertex] with { Tolerance = .1 }) };

        var result = BrepOperations.HealDegenerateEdgeSpans(record);
        await Assert.That(result.Cuts.Count).IsEqualTo(1);
        await Assert.That(result.Status).IsEqualTo(BrepDegenerateSpanRepairStatus.ValidationDidNotImprove);
        await Assert.That(result.Before!.VertexToleranceIssues[0].Kind).IsEqualTo(BrepVertexToleranceIssueKind.ExceedsLimit);
        await Assert.That(result.After!.VertexToleranceIssues[0].Kind).IsEqualTo(BrepVertexToleranceIssueKind.ExceedsLimit);
        await Assert.That(ReferenceEquals(result.Body, record)).IsTrue();
        await Assert.That(record.Edges[edge.Index].End).IsEqualTo(3);
    }

    private static BrepRecord MakeRecord(string scenario, out BrepEdgeId edgeId)
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var index = Array.FindIndex(record.Edges.ToArray(), edge => edge.Curve is SegmentRecord line &&
            line.Start.Y == 0 && line.Start.Z == 0 && line.End.Y == 0 && line.End.Z == 0);
        edgeId = new(index);
        var selected = record.Edges[index];
        var segment = (SegmentRecord)selected.Curve;
        var dt = scenario is "partial" or "movement" ? 1e-8 : 1e-9;
        var s = .3 + 3 * dt;
        var t = .6 + 3 * dt;
        double[] stations = scenario == "partial"
            ? [0, .1, .2, .3, .3 + dt, .3 + 2 * dt, s, s + (.6 - s) / 3, s + 2 * (.6 - s) / 3,
                .6, .6 + dt, .6 + 2 * dt, t, t + (1 - t) / 3, t + 2 * (1 - t) / 3, 1]
            : [0, 1d / 6, 2d / 6, .5, .5 + dt, .5 + 2 * dt, .5 + 3 * dt, 4d / 6, 5d / 6, 1];
        double[] knots = scenario == "partial" ? [0, 0, 0, 0, .3, .3, .3, s, s, s, .6, .6, .6, t, t, t, 1, 1, 1, 1] :
            [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 3];
        var points = Array.ConvertAll(stations, value => Along(segment.Start, segment.End, value));
        if (scenario == "support")
            points[1] = points[1] with { Z = .01 };
        CurveRecord curve = new SplineCurveRecord(3, [.. points], [.. knots], []);
        if (scenario is "weighted" or "varying-weights")
            curve = new HomogeneousSplineCurveRecord(3, [.. points.Select((point, i) =>
            {
                var factor = scenario == "varying-weights" && i == 4 ? 1 : 2;
                return new HomogeneousCoordinate3(new(point.X * factor, point.Y * factor, point.Z * factor), factor);
            })], [.. knots]);
        double tolerance = scenario switch { "movement" => 1e-8, "partial" => 4.5e-7, _ => 1e-3 };
        var edges = record.Edges.Select(edge => edge with { Tolerance = 1e-3 }).ToArray();
        edges[index] = selected with { Curve = curve, End = knots[^1], Tolerance = tolerance };
        var vertices = record.Vertices.Select(vertex => vertex with { Tolerance = 1e-3 }).ToArray();
        if (scenario == "endpoint")
        {
            var start = selected.StartVertex!.Value;
            vertices[start] = vertices[start] with { Point = vertices[start].Point with { Z = .01 } };
        }
        return record with
        {
            Edges = [.. edges],
            Vertices = [.. vertices],
            Loops = [.. record.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == index ? ReadTrim(trim) : trim)],
            })],
        };

        TrimRecord ReadTrim(TrimRecord trim)
        {
            var line = (SegmentRecord)trim.ParameterCurve;
            return trim with { ParameterCurve = new SplineCurveRecord(3,
                [.. stations.Select(value => Along(line.Start, line.End, value))], [.. knots], []) };
        }
    }

    private static Coordinate3 Along(Coordinate3 a, Coordinate3 b, double t) =>
        new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t), double.Lerp(a.Z, b.Z, t));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("degenerate_span_repair", "TEDTOOLKIT_DEGENERATE_SPAN_REPAIR_REFERENCE");
}
