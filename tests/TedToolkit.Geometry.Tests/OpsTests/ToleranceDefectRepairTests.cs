using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ToleranceDefectRepairTests
{
    /// <summary>Compares the complete repair, publication gate, and surviving face identities with pinned SolidCore.</summary>
    [Test]
    [Arguments("hair")]
    [Arguments("gap")]
    [Arguments("cap")]
    [Arguments("cap-gap")]
    [Arguments("low")]
    [Arguments("clean")]
    [Arguments("cut")]
    [Arguments("refused-cut")]
    [Arguments("combined")]
    public async Task Should_match_native_tolerance_defect_repair(string scenario)
    {
        var (record, expected) = await ReadFixture(scenario);
        var result = BrepOperations.HealToleranceDefects(record);
        await Assert.That(result.Edits.SpanCuts.Count).IsEqualTo((int)expected[3]);
        await Assert.That(result.Edits.EdgeCollapses.Count).IsEqualTo((int)expected[4])
            .Because(string.Join(", ", result.Edits.EdgeRefusals));
        await Assert.That(result.Edits.ReendedEdgeCount).IsEqualTo((int)expected[5]);
        await Assert.That(result.Edits.FaceCollapses.Count).IsEqualTo((int)expected[6])
            .Because(string.Join(", ", result.Edits.FaceRefusals));
        await Assert.That(result.Edits.LargestBound).IsEqualTo(expected[7]).Within(1e-10);
        var refusalCount = result.Edits.SpanRefusals.Count + result.Edits.EdgeRefusals.Count + result.Edits.FaceRefusals.Count;
        await Assert.That(refusalCount).IsEqualTo((int)expected[8]);
        if (expected[9] == 1)
            await Assert.That(result.Edits.EdgeRefusals.All(refusal => refusal.Kind == BrepShortEdgeRefusalKind.VertexFace)).IsTrue();
        if (expected[9] == 2)
            await Assert.That(result.Edits.SpanRefusals.Single().Kind).IsEqualTo(BrepDegenerateSpanRefusalKind.Movement);

        var accepted = expected[0] != 0;
        await Assert.That(result.Status).IsEqualTo(accepted ? BrepToleranceDefectRepairStatus.Repaired :
            BrepToleranceDefectRepairStatus.NoCertifiedEdit).Because(DescribeChecks(result));
        await Assert.That(result.Before is not null).IsEqualTo(expected[1] >= 0);
        await Assert.That(result.Before?.IsValid).IsEqualTo(expected[1] < 0 ? (bool?)null : expected[1] == 0);
        await Assert.That(result.After is not null).IsEqualTo(expected[2] >= 0);
        await Assert.That(result.After?.IsValid).IsEqualTo(expected[2] < 0 ? (bool?)null : expected[2] == 0);
        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)expected[10]);
        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)expected[11]);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)expected[12]);
        await Assert.That(result.FaceSources.Select(id => id.Index).Order().ToArray())
            .IsEquivalentTo(expected.Skip(15).Select(id => (int)id).ToArray());
        if (!accepted)
        {
            await Assert.That(ReferenceEquals(record, result.Body)).IsTrue();
            return;
        }

        BrepConverter.ValidateRecord(result.Body);
        var restored = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        // Use the pinned healing test's area times certified movement bound for tolerance-closed solids.
        await Assert.That(restored.GetVolume(1e-10)).IsEqualTo(expected[13]).Within(601 * result.Edits.LargestBound);
        await Assert.That(restored.GetVolume(1e-10)).IsEqualTo(expected[14]).Within(2e-7);
        await Assert.That(result.Body.Tolerance).IsEqualTo(record.Tolerance);
        await Assert.That(result.Body.Edges.All(edge => edge.Tolerance == 1e-3)).IsTrue();
        await Assert.That(result.Body.Vertices.All(vertex => vertex.Tolerance == 1e-3)).IsTrue();

        for (var i = 0; i < result.FaceSources.Count; i++)
        {
            var input = record.Faces[result.FaceSources[i].Index];
            var output = result.Body.Faces[i];
            await Assert.That(output.Plane).IsEqualTo(input.Plane);
            await Assert.That(output.ModeledDomain).IsEqualTo(input.ModeledDomain);
        }
        if (scenario.EndsWith("gap", StringComparison.Ordinal))
        {
            var corner = result.Body.Vertices.Single(vertex => vertex.Point == new Coordinate3(10, 0, 2e-4));
            await Assert.That(corner.Tolerance).IsEqualTo(1e-3);
        }
        var vertexSources = Enumerable.Range(0, record.Vertices.Length).ToArray();
        foreach (var edit in result.Edits.EdgeCollapses)
        {
            var removed = record.Edges[edit.Edge.Index];
            await Assert.That(new[] { vertexSources[removed.StartVertex!.Value], vertexSources[removed.EndVertex!.Value] })
                .IsEquivalentTo(new[] { edit.Survivor.Index, edit.Removed.Index });
            for (var i = 0; i < vertexSources.Length; i++)
                if (vertexSources[i] == edit.Removed.Index)
                    vertexSources[i] = edit.Survivor.Index;
        }
        foreach (var edit in result.Edits.FaceCollapses)
        {
            await Assert.That(result.FaceSources.Contains(edit.Face)).IsFalse();
            await Assert.That(edit.RetainedEdge.Index).IsBetween(0, record.Edges.Length - 1);
            await Assert.That(edit.RemovedEdge.Index).IsBetween(0, record.Edges.Length - 1);
        }
    }

    /// <summary>Compares the repaired three-dimensional and lifted UV boundaries of the triangular-cap regression.</summary>
    [Test]
    public async Task Should_match_the_native_repaired_cap_boundary()
    {
        var (input, expected) = await ReadFixture("cap");
        var repaired = BrepOperations.HealToleranceDefects(input);
        var (nativeOutput, _) = await SolidCoreReference.ReadRecord("tolerance_defect_repair",
            "TEDTOOLKIT_TOLERANCE_DEFECT_REPAIR_REFERENCE", "cap-healed");
        var native = BrepConverter.ToKernel(SolidCoreBrepReference.Read(nativeOutput), validateTopology: true);
        var managed = BrepConverter.ToKernel(repaired.Body, validateTopology: true);
        await Assert.That(StationGap(native.Vertices.ToArray().Select(vertex => vertex.Point).ToArray(),
            managed.Vertices.ToArray().Select(vertex => vertex.Point).ToArray())).IsLessThan(1e-10);
        await Assert.That(StationGap(ReadEdgeStations(native), ReadEdgeStations(managed))).IsLessThan(1e-10);
        await Assert.That(StationGap(ReadTrimStations(native), ReadTrimStations(managed))).IsLessThan(1e-10);
        await Assert.That(managed.GetVolume(1e-10)).IsEqualTo(native.GetVolume(1e-10)).Within(1e-8);
        await Assert.That(managed.TryGetMassProperties(1, default, out var properties, 1e-10)).IsTrue();
        await Assert.That(properties.Volume).IsEqualTo(expected[14]).Within(2e-7);
    }

    /// <summary>Certifies a local cut while retaining a record whose full check has no improvement.</summary>
    [Test]
    public async Task Should_keep_original_when_a_certified_edit_does_not_improve_validation()
    {
        var (record, _) = await ReadFixture("cut");
        var edge = Array.FindIndex(record.Edges.ToArray(), edge => edge.Curve is SplineCurveRecord { Degree: 3 });
        var vertex = record.Edges[edge].StartVertex!.Value;
        record = record with { Vertices = record.Vertices.SetItem(vertex, record.Vertices[vertex] with { Tolerance = .1 }) };

        var result = BrepOperations.HealToleranceDefects(record);
        await Assert.That(result.Edits.SpanCuts.Count).IsEqualTo(1);
        await Assert.That(result.Status).IsEqualTo(BrepToleranceDefectRepairStatus.ValidationDidNotImprove);
        await Assert.That(ReferenceEquals(record, result.Body)).IsTrue();
        await Assert.That(result.Before!.VertexToleranceIssues).IsEquivalentTo(result.After!.VertexToleranceIssues);
    }

    private static string DescribeChecks(BrepToleranceDefectRepair result) =>
        $"Before {string.Join(", ", result.Before?.Findings ?? [])}. After {string.Join(", ", result.After?.Findings ?? [])}.";

    private static Point3d[] ReadEdgeStations(Brep body)
    {
        double[] stations = [0, .5, 1];
        return body.Edges.ToArray().SelectMany(edge => stations.Select(fraction =>
            edge.Curve.Evaluate(double.Lerp(edge.Interval.Min, edge.Interval.Max, fraction)))).ToArray();
    }

    private static Point3d[] ReadTrimStations(Brep body)
    {
        var points = new List<Point3d>();
        ReadOnlySpan<double> stations = [0, .5, 1];
        foreach (var face in body.Faces)
            foreach (var id in face.Loops)
            {
                var loop = body.GetLoop(id);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i).ParameterCurve;
                    foreach (var fraction in stations)
                    {
                        var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, fraction));
                        points.Add((face.Plane as ISurface3d ?? face.Surface).Evaluate(uv.X, uv.Y));
                    }
                }
            }
        return points.ToArray();
    }

    private static double StationGap(Point3d[] left, Point3d[] right) => Math.Max(
        left.Max(point => right.Min(other => point.OffsetFrom(other).Length)),
        right.Max(point => left.Min(other => point.OffsetFrom(other).Length)));

    private static async Task<(BrepRecord Record, double[] Observations)> ReadFixture(string scenario)
    {
        var (record, observations) = await SolidCoreReference.ReadRecord("tolerance_defect_repair",
            "TEDTOOLKIT_TOLERANCE_DEFECT_REPAIR_REFERENCE", $"{scenario}-record");
        return (SolidCoreBrepReference.Read(record), observations[scenario]);
    }
}
