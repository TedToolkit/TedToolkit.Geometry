namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepThroughRadialTests
{
    [Test]
    public async Task Should_report_the_two_native_radial_decreases_after_sweeping_a_wire_through_a_box()
    {
        // SolidCore d8b62e4fedef39826d12e5956c7ebcd4402c23e6, intersect-box-through.
        // The result retains both boundary spines with SmEdge test #9 at −270 degrees.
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
        await Assert.That(report.TopologyIssues.Count).IsEqualTo(0);
        var findings = report.Findings.Where(finding => finding.Kind == BrepValidationKind.EdgeRadialOrder).ToArray();
        await Assert.That(findings.Length).IsEqualTo(2);
        var expected = new HashSet<(Point3d Start, Point3d End)>
        {
            (new(0, 7, 0), new(0, 7, 2)), (new(3, 7, 0), new(3, 7, 2)),
        };
        foreach (var finding in findings)
        {
            await Assert.That(finding.Severity).IsEqualTo(BrepValidationSeverity.Failure);
            var id = new BrepEdgeId(finding.Index);
            var edge = body.GetEdge(id);
            var a = body.GetVertex(edge.StartVertex!.Value).Point;
            var b = body.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(expected.Remove((a, b)) || expected.Remove((b, a))).IsTrue();
            var check = body.CheckEdgeRadialOrder(id);
            await Assert.That(check.Status).IsEqualTo(BrepEdgeRadialOrderStatus.OutOfOrder);
            await Assert.That(check.AngleDecrease!.Value).IsEqualTo(3 * Math.PI / 2).Within(1e-12);
        }
        await Assert.That(expected.Count).IsEqualTo(0);
    }
}
