namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepUvTrimOwnershipTests
{
    [Test]
    public async Task Should_report_the_native_uv_trim_owners_left_by_a_wire_swept_through_a_box()
    {
        // SolidCore d8b62e4fedef39826d12e5956c7ebcd4402c23e6.
        // The public intersect-box-through sweep succeeds. Its subsequent body check reports
        // SmEdgeuse test #6 on both primary trims of each of the five new imprint edges.
        Point3d start = new(-1, 3, 0), end = new(4, 3, 0);
        var wire = new Brep([new(start), new(end)],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var source = BrepStitcher.Compose([stock, wire]);
        await Assert.That(source.TrySweepPlanarBody(new(0, 0, 4), out var result)).IsTrue();
        var body = result!;

        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.GeometryChecked).IsTrue();
        var findings = report.Findings.Where(finding => finding.Kind == BrepValidationKind.EdgeTrimOwner).ToArray();
        await Assert.That(findings.Length).IsEqualTo(10);
        var spans = new HashSet<(Point3d Start, Point3d End)>
        {
            (new(0, 3, 0), new(0, 3, 2)), (new(3, 3, 0), new(3, 3, 2)),
            (new(0, 3, 2), new(0, 3, 4)), (new(3, 3, 2), new(3, 3, 4)), (new(0, 3, 4), new(3, 3, 4)),
        };
        foreach (var group in findings.GroupBy(finding => finding.Index))
        {
            var edge = body.GetEdge(new(group.Key));
            var a = body.GetVertex(edge.StartVertex!.Value).Point;
            var b = body.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(spans.Remove((a, b)) || spans.Remove((b, a))).IsTrue();
            await Assert.That(group.Count()).IsEqualTo(2);
            await Assert.That(group.Select(finding => finding.Occurrence).Distinct().Count()).IsEqualTo(2);
            foreach (var finding in group)
            {
                await Assert.That(finding.Severity).IsEqualTo(BrepValidationSeverity.Failure);
                var trim = body.CheckEdgeTrim(finding.Occurrence!.Value);
                await Assert.That(trim.Issues).IsEqualTo(BrepEdgeTrimIssues.OwnerMismatch);
                await Assert.That(trim.ApproximateLiftLength.HasValue).IsFalse();
            }
        }
        await Assert.That(spans.Count).IsEqualTo(0);

        var reflected = body.Copy().WithTolerance(body.Tolerance * 2).Scale(new(-1, 1, 1));
        var reflectedOwners = reflected.CheckBrep(BrepValidationLevel.Full).Findings
            .Where(finding => finding.Kind == BrepValidationKind.EdgeTrimOwner).ToHashSet();
        await Assert.That(reflectedOwners.SetEquals(findings)).IsTrue();
    }
}
