using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundarySheetTests
{
    private static readonly Coordinate3[] Quad = [default, new(10, 0, 0), new(10, 10, 5), new(0, 10, 0)];
    private static readonly (double U, double V)[] SampleSites =
        [(0, 0), (1, 0), (0, 1), (1, 1), (.37, .62), (.6, .3), (.5, .5), (0, .5), (.5, 1)];

    [Test]
    [Arguments("quad-lines")]
    [Arguments("quad-splines")]
    [Arguments("triangle")]
    [Arguments("octant")]
    [Arguments("ruled")]
    [Arguments("ruled-reversed")]
    [Arguments("ruled-distinct-knots")]
    [Arguments("quad-small-gap")]
    public async Task Should_match_native_sheet_charts_and_boundary_topology(string scenario)
    {
        var curves = SingleFaceCurves(scenario);
        var ruled = scenario.StartsWith("ruled", StringComparison.Ordinal);
        var record = ruled ? BrepOperations.CreateRuledSheet(curves[0], curves[1], reverseLast: scenario == "ruled-reversed") :
            BrepOperations.CreateBoundarySheet(curves);
        var body = await CheckSheet(record, scenario, 1e-8);
        var face = body.GetFace(new(0)).Surface;
        var domain = face.ActiveSurfaceBounds;

        if (scenario is "triangle" or "octant")
        {
            await Assert.That(record.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
            var a = face.Evaluate(domain.Min.X, domain.Min.Y);
            var b = face.Evaluate(domain.Min.X, domain.Max.Y);
            await Assert.That(a.OffsetFrom(b).Length).IsLessThan(1e-12);
            if (scenario == "octant")
            {
                for (var i = 0; i <= 8; i++)
                {
                    var u = domain.U.Evaluate(i / 8d);
                    var v = domain.V.Evaluate(i / 8d);
                    foreach (var point in new[] { face.Evaluate(u, domain.Min.Y), face.Evaluate(u, domain.Max.Y), face.Evaluate(domain.Max.X, v) })
                        await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(10d).Within(1e-10);
                }
            }
        }
        else if (scenario == "ruled-distinct-knots")
        {
            await Assert.That(face.KnotsU.Contains(.4)).IsTrue();
            await Assert.That(face.KnotsU.Contains(.4004)).IsTrue();
            var a = CurveConverter.ToKernel(curves[0]);
            var b = CurveConverter.ToKernel(curves[1]);
            foreach (var u in new[] { .3998, .4, .4002, .4004, .4006 })
            {
                await Assert.That(face.Evaluate(u, 0).OffsetFrom(a.Evaluate(u)).Length).IsLessThan(1e-11);
                await Assert.That(face.Evaluate(u, 1).OffsetFrom(b.Evaluate(u)).Length).IsLessThan(1e-11);
            }
        }
        else if (scenario == "quad-small-gap")
            await Assert.That(face.Evaluate(domain.Max.X, domain.Min.Y).X).IsEqualTo(10.0000005).Within(1e-11);

        if (scenario is "quad-lines" or "triangle" or "octant")
        {
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.04, maximumEdgeLength: 2));
            await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
        }
    }

    [Test]
    [Arguments("flat", 5, false, false)]
    [Arguments("saddle", 5, true, false)]
    [Arguments("translated", 5, true, true)]
    [Arguments("triangle", 3, false, false)]
    public async Task Should_certify_the_original_boundary_and_weld_the_radial_mesh_edges(string scenario, int count, bool curved, bool translated)
    {
        var curves = FanCurves(count, curved, translated ? new(2e5, -3e5, 4e5) : default);
        var (record, certificate) = BrepOperations.CreateNSidedSheet(curves);
        var body = await CheckSheet(record, "fan-" + scenario, translated ? 1e-7 : 1e-8);
        var expected = (await LoftCircleMatchingTests.ReadNative())["boundary-fan-" + scenario + "-certificate"];
        await Assert.That(certificate.BoundaryDeviationBound).IsEqualTo(Math.Max(expected[0], expected[1])).Within(1e-8);
        await Assert.That(certificate.SeamGapBound).IsEqualTo(expected[2]).Within(1e-8);
        await Assert.That(certificate.BoundaryDeviationBound).IsLessThan(Brep.DefaultTolerance);
        await Assert.That(certificate.SeamGapBound).IsLessThan(Brep.DefaultTolerance);
        await Assert.That(record.Faces.Length).IsEqualTo(count);
        await Assert.That(record.Shells.Length).IsEqualTo(1);

        var asSplines = curves.Select(curve => CurveConverter.ToKernel(curve) switch
        {
            LineSegment3d segment => segment.ToBSplineCurve(),
            BSplineCurve spline => spline,
            _ => throw new InvalidOperationException(),
        }).ToArray();
        for (var i = 0; i < count; i++)
        {
            var first = body.GetFace(new(i)).Surface;
            var next = body.GetFace(new((i + 1) % count)).Surface;
            var a = first.ActiveSurfaceBounds;
            var b = next.ActiveSurfaceBounds;
            for (var j = 0; j <= 8; j++)
            {
                var fraction = j / 8d;
                var edge = asSplines[i];
                var u = a.U.Evaluate(fraction);
                var v = a.V.Evaluate(fraction);
                var p = first.Evaluate(u, a.Min.Y);
                var q = next.Evaluate(b.Min.X, b.V.Evaluate(fraction));
                var rounding = translated ? 4e-10 : 1e-13;
                await Assert.That(p.OffsetFrom(edge.Evaluate(fraction / 2)).Length)
                    .IsLessThanOrEqualTo(certificate.BoundaryDeviationBound + rounding);
                await Assert.That(q.OffsetFrom(edge.Evaluate(1 - fraction / 2)).Length)
                    .IsLessThanOrEqualTo(certificate.BoundaryDeviationBound + rounding);
                var radial = first.Evaluate(a.Max.X, v);
                await Assert.That(radial.OffsetFrom(next.Evaluate(b.U.Evaluate(fraction), b.Max.Y)).Length)
                    .IsLessThanOrEqualTo(certificate.SeamGapBound + rounding);
            }
        }
        if (scenario == "flat")
        {
            var viaBoundary = BrepOperations.CreateBoundarySheet(curves);
            await Assert.That(viaBoundary.Faces.Length).IsEqualTo(count);
        }
        if (!translated)
        {
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.03, maximumEdgeLength: 2));
            await Assert.That(mesh.GetFacesWithTriangles(count).All(covered => covered)).IsTrue();
            var faceVertices = mesh.Triangles.GroupBy(triangle => triangle.Face).ToDictionary(group => group.Key,
                group => group.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).ToHashSet());
            for (var i = 0; i < count; i++)
                await Assert.That(faceVertices[i].Intersect(faceVertices[(i + 1) % count]).Count()).IsGreaterThanOrEqualTo(2);
            if (!curved)
            {
                var area = 50 * count * Math.Sin(Math.Tau / count);
                await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(1e-7);
                await Assert.That(mesh.Triangles.Sum(triangle =>
                {
                    var a = Point(mesh.Vertices[triangle.A]);
                    var b = Point(mesh.Vertices[triangle.B]);
                    var c = Point(mesh.Vertices[triangle.C]);
                    return .5 * b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length;
                })).IsEqualTo(area).Within(1e-7);
            }
        }
    }

    [Test]
    public async Task Should_return_join_diagnostics_and_refuse_unsupported_fans()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["boundary-sheet-refusals"];
        var p = Quad;
        CurveRecord[] gapped = [new SegmentRecord(p[0], p[1]), new SegmentRecord(p[1], p[2]), new SegmentRecord(p[2], new(0, 10, 1)),
            new SegmentRecord(p[3], p[0])];
        CurveRecord[] open = [new SegmentRecord(p[0], p[1]), new SegmentRecord(p[1], p[2]), new SegmentRecord(p[2], p[3]),
            new SegmentRecord(p[3], new(0, 2, 0))];
        var offset = 0;
        foreach (var curves in new[] { gapped, open })
        {
            try
            {
                _ = BrepOperations.CreateBoundarySheet(curves);
                throw new InvalidOperationException("The boundary should have been refused.");
            }
            catch (BrepBoundaryGapException error)
            {
                await Assert.That(error.JoinIndex).IsEqualTo((int)native[offset]);
                await Assert.That(error.Gap).IsEqualTo(native[offset + 1]).Within(1e-12);
            }
            offset += 2;
        }
        await Assert.That(native[4..]).IsEquivalentTo(new[] { 1d, 1d, 1d });
        await Assert.That(() => BrepOperations.CreateBoundarySheet(gapped.AsSpan(0, 2))).Throws<ArgumentException>();
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 5);
        await Assert.That(() => BrepOperations.CreateRuledSheet(circle, gapped[0])).Throws<ArgumentException>();
        var flat = FanCurves(5, false, default);
        var first = (SegmentRecord)flat[0];
        flat[0] = new SplineCurveRecord(1, [first.Start, first.End], [0, 0, 1, 1], [1, 2]);
        await Assert.That(() => BrepOperations.CreateNSidedSheet(flat)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.CreateBoundarySheet(open, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_balance_constant_weights_and_report_a_certificate_that_exceeds_tolerance()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["boundary-fan-kernel-checks"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d, 1d, 1d });
        var flat = FanCurves(5, false, default).Cast<SegmentRecord>()
            .Select(line => new LineSegment3d(Point(line.Start), Point(line.End)).ToBSplineCurve()).ToArray();
        var original = flat[0];
        flat[0] = new(1, original.ControlPoints, original.Knots, [2, 2]);
        var fill = BSplineSurface.CreateCertifiedNSidedPatch(flat);
        await Assert.That(fill.Patches.Length).IsEqualTo(5);
        await Assert.That(fill.Patches.All(patch => patch.Weights.IsEmpty)).IsTrue();
        try
        {
            _ = BSplineSurface.CreateCertifiedNSidedPatch(flat, 1e-16);
            throw new InvalidOperationException("The fan should have reported insufficient certificate precision.");
        }
        catch (NSidedPatchToleranceException error)
        {
            await Assert.That(error.Certificate.BoundaryDeviationBound).IsGreaterThan(error.Tolerance);
        }
        await Assert.That(() => BSplineSurface.CreateCertifiedNSidedPatch(flat, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.CreateCertifiedNSidedPatch(flat.AsSpan(0, 2))).Throws<ArgumentException>();
    }

    private static async Task<Brep> CheckSheet(BrepRecord record, string scenario, double tolerance)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var native = (await LoftCircleMatchingTests.ReadNative())["boundary-" + scenario];
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 1)).IsEqualTo((int)native[3]);
        await Assert.That(Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 2)).IsEqualTo((int)native[4]);
        await Assert.That(body.IsManifoldSolid).IsFalse();

        var remaining = body.Faces.ToArray().Select(face => face.Surface).ToList();
        var index = 5;
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var corner = new Point3d(native[index + 4], native[index + 5], native[index + 6]);
            var chart = remaining.MinBy(face => face.Evaluate(face.DomainU.Start, face.DomainV.Start).OffsetFrom(corner).Length)!;
            remaining.Remove(chart);
            var domain = chart.ActiveSurfaceBounds;
            await Assert.That(domain.Min.X).IsEqualTo(native[index++]).Within(1e-10);
            await Assert.That(domain.Min.Y).IsEqualTo(native[index++]).Within(1e-10);
            await Assert.That(domain.Max.X).IsEqualTo(native[index++]).Within(1e-10);
            await Assert.That(domain.Max.Y).IsEqualTo(native[index++]).Within(1e-10);
            foreach (var (u, v) in SampleSites)
            {
                var actual = chart.Evaluate(domain.U.Evaluate(u), domain.V.Evaluate(v));
                var expected = new Point3d(native[index], native[index + 1], native[index + 2]);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(tolerance)
                    .Because($"face {i} at fractions ({u}, {v}) should match the pinned surface");
                index += 3;
            }
        }
        return body;
    }

    private static CurveRecord[] SingleFaceCurves(string name)
    {
        var p = Quad;
        var radius = Math.Sqrt(.5);
        Coordinate3 x = new(10, 0, 0), y = new(0, 10, 0), z = new(0, 0, 10);
        Coordinate3[] triangle = [default, new(40, 0, 0), new(20, 35, 0)];
        return name switch
        {
            "quad-lines" => [new SegmentRecord(p[0], p[1]), new SegmentRecord(p[2], p[1]), new SegmentRecord(p[2], p[3]), new SegmentRecord(p[3], p[0])],
            "quad-splines" => Enumerable.Range(0, 4).Select(i => (CurveRecord)Bulge(p[i], p[(i + 1) % 4], i + 1)).ToArray(),
            "triangle" => Enumerable.Range(0, 3).Select(i => (CurveRecord)Bulge(triangle[i], triangle[(i + 1) % 3], 1.2)).ToArray(),
            "octant" => [Arc(x, new(10, 10, 0), y), Arc(y, new(0, 10, 10), z), Arc(z, new(10, 0, 10), x)],
            "ruled" or "ruled-reversed" => [Bulge(default, new(10, 0, 0), 2), new SegmentRecord(new(0, 5, 3), new(10, 5, 8))],
            "ruled-distinct-knots" => [new SplineCurveRecord(2, [default, new(1, 2, 0), new(3, -1, 0), new(5, 0, 0)], [0, 0, 0, .4, 1, 1, 1], []),
                new SplineCurveRecord(2, [new(2, 0, 5), new(2, 1, 5), new(5, 2, 5), new(6, 0, 5)], [0, 0, 0, .4004, 1, 1, 1], [])],
            _ => [new SegmentRecord(p[1], p[0]), new SegmentRecord(new(10.000001, 0, 0), p[2]),
                new SegmentRecord(p[2], p[3]), new SegmentRecord(p[3], p[0])],
        };

        SplineCurveRecord Arc(Coordinate3 start, Coordinate3 middle, Coordinate3 end) =>
            new(2, [start, middle, end], [0, 0, 0, 1, 1, 1], [1, radius, 1]);
    }

    private static SplineCurveRecord Bulge(Coordinate3 a, Coordinate3 b, double up) =>
        new(2, [a, new((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2 + up), b], [0, 0, 0, 1, 1, 1], []);

    private static CurveRecord[] FanCurves(int count, bool curved, Coordinate3 offset)
    {
        var p = Enumerable.Range(0, count).Select(i =>
        {
            var angle = Math.Tau * i / count;
            return (X: 10 * Math.Cos(angle), Y: 10 * Math.Sin(angle));
        }).ToArray();
        var curves = new CurveRecord[count];
        for (var i = 0; i < count; i++)
        {
            var a = p[i];
            var b = p[(i + 1) % count];
            var first = At(a.X, a.Y);
            var last = At(b.X, b.Y);
            curves[i] = curved ? new SplineCurveRecord(3, [first, OnChord(1d / 3), OnChord(2d / 3), last],
                [0, 0, 0, 0, 1, 1, 1, 1], []) : new SegmentRecord(first, last);

            Coordinate3 OnChord(double t) => At(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
        }
        return curves;

        Coordinate3 At(double x, double y) => new(x + offset.X, y + offset.Y, (curved ? x * y / 50 : 0) + offset.Z);
    }

    private static Point3d Point(Coordinate3 point) => new(point.X, point.Y, point.Z);
}
