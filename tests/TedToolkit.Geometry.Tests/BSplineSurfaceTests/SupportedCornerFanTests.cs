using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class SupportedCornerFanTests
{
    [Test]
    [Arguments("planar", 0d, false)]
    [Arguments("saddle", .08, false)]
    [Arguments("mixed-support-senses", .08, true)]
    [Arguments("reversed-edge-storage", .08, false)]
    public async Task Should_match_the_native_supported_fan_and_join_its_radial_sides(string name, double amplitude, bool flipCharts)
    {
        var reference = await SolidCoreReference.ReadObservations("supported_corner_fan", "TEDTOOLKIT_SUPPORTED_CORNER_FAN_REFERENCE");
        var edges = MakeSides(amplitude, flipCharts);
        var patches = BSplineSurface.CreateNSidedCornerPatches(edges, tangencyToleranceRadians: .007);
        await Assert.That(patches.Length).IsEqualTo(edges.Length);
        (double U, double V)[] sites = [(0, 0), (.27, .36), (.76, .61), (1, 0), (0, 1), (1, 1)];
        for (var i = 0; i < patches.Length; i++)
        {
            var row = reference[$"{name}-{i}"];
            var index = 2;
            var patch = patches[i];
            await Assert.That(patch.ControlPointCountU).IsEqualTo((int)row[0]);
            await Assert.That(patch.ControlPointCountV).IsEqualTo((int)row[1]);
            foreach (var (u, v) in sites)
            {
                var expected = new Point3d(row[index], row[index + 1], row[index + 2]);
                index += 3;
                await Assert.That(Evaluate(patch, u, v).OffsetFrom(expected).Length).IsLessThan(2e-7);
            }
            var next = patches[(i + 1) % patches.Length];
            var edge = edges[i].Boundary;
            for (var j = 0; j <= 12; j++)
            {
                var t = j / 12d;
                await Assert.That(Evaluate(patch, t, 0).OffsetFrom(edge.Evaluate(.5 * t)).Length).IsLessThan(1e-9);
                await Assert.That(Evaluate(next, 0, t).OffsetFrom(edge.Evaluate(1 - .5 * t)).Length).IsLessThan(1e-9);
                await Assert.That(Evaluate(patch, 1, t).OffsetFrom(Evaluate(next, t, 1)).Length).IsLessThan(1e-9);
            }
        }
    }

    [Test]
    public async Task Should_refuse_missing_support_disconnected_loops_and_cancellation()
    {
        var edges = MakeSides(.08, false);
        await Assert.That(() => BSplineSurface.CreateNSidedCornerPatches(edges, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        var first = edges[0];
        edges[0] = first with { Support = null };
        await Assert.That(() => BSplineSurface.CreateNSidedCornerPatches(edges)).Throws<ArgumentException>();
        edges[0] = first with { Boundary = first.Boundary.Reverse() };
        await Assert.That(() => BSplineSurface.CreateNSidedCornerPatches(edges)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_shared_radial_edges_through_record_and_tessellation()
    {
        var sides = MakeSides(0, true);
        var (sheet, certificate) = BrepPrimitives.CreateNSidedCornerSheet(sides, tangencyToleranceRadians: .007);
        await Assert.That(certificate.BoundaryDeviationBound).IsLessThan(1e-6);
        await Assert.That(certificate.SeamGapBound).IsLessThan(1e-6);
        var record = BrepConverter.ToRecord(sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo(sides.Length);
        await Assert.That(record.Vertices.Length).IsEqualTo(2 * sides.Length + 1);
        await Assert.That(record.Edges.Length).IsEqualTo(3 * sides.Length);
        var shared = record.Loops.SelectMany(loop => loop.Trims).GroupBy(trim => trim.Edge)
            .Where(group => group.Count() == 2).ToArray();
        await Assert.That(shared.Length).IsEqualTo(sides.Length);
        await Assert.That(shared.All(group => group.Select(trim => trim.IsReversed).Distinct().Count() == 2)).IsTrue();

        var reloaded = BrepConverter.ToKernel(record, validateTopology: true);
        var expectedArea = .5 * sides.Sum(side =>
        {
            var a = side.Boundary.Evaluate(0);
            var b = side.Boundary.Evaluate(1);
            return a.X * b.Y - a.Y * b.X;
        });
        await Assert.That(reloaded.GetSurfaceArea(1e-8)).IsEqualTo(expectedArea).Within(1e-7);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.005, maximumEdgeLength: .15));
        await Assert.That(mesh.GetFacesWithTriangles(sides.Length).All(covered => covered)).IsTrue();
        var verticesByFace = mesh.Triangles.GroupBy(triangle => triangle.Face).ToDictionary(group => group.Key,
            group => group.SelectMany(triangle => new[] { triangle.A, triangle.B, triangle.C }).ToHashSet());
        for (var i = 0; i < sides.Length; i++)
            await Assert.That(verticesByFace[i].Intersect(verticesByFace[(i + 1) % sides.Length]).Count()).IsGreaterThanOrEqualTo(2);
    }

    private static Point3d Evaluate(BSplineSurface surface, double u, double v) =>
        surface.Evaluate(double.Lerp(surface.DomainU.Start, surface.DomainU.End, u),
            double.Lerp(surface.DomainV.Start, surface.DomainV.End, v));

    private static CoonsCornerSide[] MakeSides(double amplitude, bool flipCharts)
    {
        Point2d[] loop = [new(.12, 0), new(.77, 0), new(.9, .48), new(.68, .79), new(.24, .75)];
        var forward = Support(0, 1);
        var opposite = Support(1, 0);
        var sides = new CoonsCornerSide[loop.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var a = loop[i];
            var b = loop[(i + 1) % loop.Length];
            var flip = flipCharts && i % 2 == 1;
            var edge = new BSplineCurve(2, [Point(a.X, a.Y),
                new Point3d(.5 * (a.X + b.X), .5 * (a.Y + b.Y), .5 * amplitude * (a.X * b.Y + b.X * a.Y)),
                Point(b.X, b.Y)], [0, 0, 0, 1, 1, 1]);
            var uv = new LineSegment3d(new(flip ? 1 - a.X : a.X, a.Y, 0), new(flip ? 1 - b.X : b.X, b.Y, 0)).ToBSplineCurve();
            sides[i] = new(edge, new(flip ? opposite : forward, uv));
        }
        return sides;

        Point3d Point(double x, double y) => new(x, y, amplitude * x * y);
        BSplineSurface Support(double first, double last) =>
            new(1, 1, [Point(first, 0), Point(first, 1), Point(last, 0), Point(last, 1)], [0, 0, 1, 1], [0, 0, 1, 1]);
    }
}
