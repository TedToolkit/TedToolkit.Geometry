using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBoundedLineEdgeRecordTests
{
    [Test]
    public async Task Should_refuse_a_line_whose_endpoint_spline_loses_the_interior_clock()
    {
        var line = new Line3d(new(1e16, 0, 0), new(-1e16, 0, 0));
        var station = Math.BitIncrement(1d);
        var interval = new ParameterInterval(1, 1 + 5 * (station - 1));
        var held = line.GetSplinePart(interval);
        var wire = new Brep([new(line.Evaluate(interval.Min)), new(line.Evaluate(interval.Max))],
            [new(line, interval, new(0), new(1))], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        await Assert.That(held.ControlPoints[0] == held.ControlPoints[1]).IsFalse();
        await Assert.That(line.Evaluate(station).OffsetFrom(held.Evaluate(station)).Length).IsGreaterThan(wire.Tolerance);
        await Assert.That(() => BrepConverter.ToRecordWithRadialUses(wire)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_export_a_bounded_line_carrier_in_its_original_edge_clock()
    {
        // The #18166 carried SMB has unbounded line C21 with speed 12 and edge E21
        // trimmed to [1/24, 11/12]. Reproduce its clock on a closed planar box edge.
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -10.5, -100)), 48.5, 10.5, 36);
        var edges = stock.Edges.ToArray();
        var axisStart = new Point3d(0, -10.5, -64);
        var axisEnd = new Point3d(0, 0, -64);
        var id = new BrepEdgeId(Enumerable.Range(0, edges.Length).Single(i =>
        {
            var candidate = edges[i];
            var endpoints = (stock.GetVertex(candidate.StartVertex!.Value).Point, stock.GetVertex(candidate.EndVertex!.Value).Point);
            return endpoints == (axisStart, axisEnd) || endpoints == (axisEnd, axisStart);
        }));
        var edge = edges[id.Index];
        var from = stock.GetVertex(edge.StartVertex!.Value).Point;
        var increasing = from == axisStart;
        var line = new Line3d(new(0, increasing ? -11 : .5, -64), new(0, increasing ? 12 : -12, 0));
        var interval = new ParameterInterval(1d / 24, 11d / 12);
        edges[id.Index] = edge with { Curve = line, Interval = interval, Tolerance = 5e-6, MassAttribute = new(2, .25) };
        var loops = stock.Loops.ToArray();
        foreach (var use in stock.GetRadialEdgeUses(id).ToArray())
        {
            var loopId = stock.GetFace(use.Face).Loops[use.LoopIndex];
            var loop = loops[loopId.Index];
            var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
            var trim = trims[use.TrimIndex];
            var uv = ((LineSegment3d)trim.ParameterCurve).ToBSplineCurve().Reparameterize(interval);
            trims[use.TrimIndex] = trim with { ParameterCurve = uv };
            loops[loopId.Index] = new(trims);
        }
        var source = new Brep(stock.Vertices.ToArray(), edges, loops, stock.Faces.ToArray(),
            stock.Shells.ToArray(), stock.Regions.ToArray(), stock.Tolerance);
        var sourceCheck = source.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(sourceCheck.IsValid).IsTrue().Because(string.Join(" | ", sourceCheck.Findings));
        var radial = source.GetRadialEdgeUses(id).ToArray();
        await Assert.That(radial.Length).IsEqualTo(2);

        var exported = BrepConverter.ToRecordWithRadialUses(source);
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.SerializeToUtf8Bytes(exported))
            ?? throw new InvalidOperationException("The portable record did not deserialize.");
        copy.ValidateTopology(requireMatchingTrimParameters: true);
        var record = copy.Edges[id.Index];
        if (record.Curve is not SplineCurveRecord spline)
            throw new InvalidOperationException("The finite edge must use a portable spline carrier.");
        await Assert.That(spline.Degree).IsEqualTo(1);
        await Assert.That(spline.Knots.SequenceEqual(new[] { interval.Min, interval.Min, interval.Max, interval.Max })).IsTrue();
        await Assert.That((record.Start, record.End)).IsEqualTo((interval.Min, interval.Max));
        await Assert.That((record.StartVertex, record.EndVertex)).IsEqualTo((edge.StartVertex?.Index, edge.EndVertex?.Index));
        await Assert.That(record.IsRayTraversalReversed).IsEqualTo(edge.RayTraversalIsReversed);
        await Assert.That(record.Tolerance).IsEqualTo(5e-6);
        await Assert.That(record.MassAttribute).IsEqualTo(new MassAttributeRecord(2, .25));
        await Assert.That(record.CurveLabel).IsNull();

        var restored = BrepConverter.ToKernel(copy, validateTopology: true);
        var restoredCheck = restored.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(restoredCheck.IsValid).IsTrue().Because(string.Join(" | ", restoredCheck.Findings));
        await Assert.That(restored.GetRadialEdgeUses(id).SequenceEqual(radial)).IsTrue();
        await Assert.That(restored.TryBoundEdgeTrimGap(id, 1e-10, out _)).IsTrue();
        var output = restored.GetEdge(id);
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var parameter = interval.Evaluate(fraction);
            await Assert.That(output.Curve.Evaluate(parameter).OffsetFrom(line.Evaluate(parameter)).Length).IsLessThan(1e-13);
        }
    }
}
