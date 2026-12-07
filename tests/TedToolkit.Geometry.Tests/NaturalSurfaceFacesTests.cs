using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class NaturalSurfaceFacesTests
{
    [Test]
    [Arguments("interior-v", 12d, 2)]
    [Arguments("interior-u", 12d, 2)]
    [Arguments("partial-pole", 32d, 2)]
    [Arguments("horn", 4d * Math.PI * Math.PI, 2)]
    [Arguments("ring", 6d * Math.PI * Math.PI, 0)]
    public async Task Should_match_the_native_patches_and_keep_collapsed_sides_as_vertices(string scenario, double area, int poles)
    {
        var source = Surface(scenario);
        var record = BrepOperations.CreateSurfaceFaces((SplineSurfaceRecord)SurfaceConverter.ToRecord(source));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var native = (await LoftCircleMatchingTests.ReadNative())["natural-faces-" + scenario];
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.IsManifoldSolid).IsFalse();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var location = new BrepFaceId(i);
            var chart = body.GetFace(location).Surface.ActiveSurfaceBounds;
            var offset = 1 + 5 * i;
            await Assert.That(chart.Min.X).IsEqualTo(native[offset]).Within(1e-12);
            await Assert.That(chart.Min.Y).IsEqualTo(native[offset + 1]).Within(1e-12);
            await Assert.That(chart.Max.X).IsEqualTo(native[offset + 2]).Within(1e-12);
            await Assert.That(chart.Max.Y).IsEqualTo(native[offset + 3]).Within(1e-12);
            await Assert.That(body.TryGetFaceAreaCentroid(location, out var measured, 1e-8)).IsTrue();
            await Assert.That(measured.Area).IsEqualTo(native[offset + 4]).Within(1e-6);
        }
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(1e-6);
        var singular = record.Loops.SelectMany(loop => loop.Trims).Where(trim => trim.SingularVertex.HasValue).ToArray();
        await Assert.That(singular.Length).IsEqualTo(poles);
        if (poles > 0)
        {
            var vertex = singular[0].SingularVertex!.Value;
            await Assert.That(singular.All(trim => trim.SingularVertex == vertex)).IsTrue();
            await Assert.That(record.Vertices[vertex].Point).IsEqualTo(default);
        }
        if (scenario == "partial-pole")
        {
            await Assert.That(record.Loops.Count(loop => loop.Trims.Length == 5)).IsEqualTo(1);
            var shared = Enumerable.Range(0, body.Edges.Length).Count(i => body.GetRadialEdgeUses(new(i)).Length == 2);
            await Assert.That(shared).IsEqualTo(2);
        }

        var curved = scenario is "horn" or "ring";
        var mesh = curved ? BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .15)
        {
            UseStructuredFaceGrids = true,
        }) : BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var meshArea = mesh.Triangles.Sum(triangle =>
        {
            var a = Point(mesh.Vertices[triangle.A]);
            var b = Point(mesh.Vertices[triangle.B]);
            var c = Point(mesh.Vertices[triangle.C]);
            return .5 * b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length;
        });
        await Assert.That(meshArea).IsEqualTo(area).Within(curved ? .15 : 1e-7);
    }

    private static BSplineSurface Surface(string key)
    {
        if (key is "horn" or "ring")
            return Torus(key == "horn" ? 2 : 3);
        Point3d[] first = [new(-4, 0, 0), default, new(4, 0, 0)];
        Point3d[] second = [new(-4, 0, -3), default, new(4, 0, 3)];
        double[] single = [0, 0, 1, 1];
        double[] middle = [0, 0, .5, 1, 1];
        return key switch
        {
            "interior-u" => new(1, 1, [first[0], second[0], first[1], second[1], first[2], second[2]], middle, single),
            "partial-pole" => new(1, 1, [.. first, .. second, new(-4, 2, -3), new(0, 2, 0), new(4, 2, 3)], middle, middle),
            _ => new(1, 1, [.. first, .. second], single, middle),
        };
    }

    private static BSplineSurface Torus(double major)
    {
        var w = Math.Sqrt(.5);
        (double X, double Y, double Weight)[] controls = [(1, 0, 1), (1, 1, w), (0, 1, 1), (-1, 1, w), (-1, 0, 1),
            (-1, -1, w), (0, -1, 1), (1, -1, w), (1, 0, 1)];
        var points = new List<Point3d>();
        var weights = new List<double>();
        foreach (var (x, y, wx) in controls.AsSpan(0, 3))
            foreach (var (a, b, wa) in controls)
            {
                var radius = major + 2 * a;
                points.Add(new(radius * x, radius * y, 2 * b));
                weights.Add(wx * wa);
            }
        return new(2, 2, points.ToArray(), [0, 0, 0, 1, 1, 1], [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], weights.ToArray());
    }

    private static Point3d Point(Coordinate3 point) => new(point.X, point.Y, point.Z);
}
