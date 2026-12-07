using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class MeshIsoparametricLinesTests
{
    private static readonly BrepTessellationOptions Options = new(.04) { RefineSurfaceInterior = true };

    /// <summary>Matches the pinned box's line coverage and keeps each run on its own face.</summary>
    [Test]
    public async Task Should_sample_the_two_interior_lines_of_each_box_face()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var record = BrepConverter.ToRecord(body);
        var lines = BrepTessellator.GetIsoparametricPolylines(record, 1, 1, Options);
        var expected = (await Native())["isoparms-box"];
        var lengths = lines.Select(line => line.Points[^1].OffsetFrom(line.Points[0]).Length).Order().ToArray();

        await Assert.That(lengths.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < lengths.Length; i++)
            await Assert.That(lengths[i]).IsEqualTo(expected[i]).Within(1e-10);
        foreach (var line in lines)
        {
            var face = body.GetFace(new(line.Face));
            var surface = face.Surface;
            var domain = face.ModeledDomain ?? surface.ActiveSurfaceBounds;
            var axis = line.Axis == SurfaceParameterAxis.U ? domain.U : domain.V;
            await Assert.That(line.Parameter).IsEqualTo(axis.Midpoint).Within(1e-12);
        }
    }

    /// <summary>Matches the pinned sphere's unsplit pole-to-pole lines and closed parallel runs.</summary>
    [Test]
    public async Task Should_reach_both_sphere_poles_and_close_the_periodic_parallels()
    {
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 4));
        var native = (await Native())["isoparms-sphere"];
        var lines = BrepTessellator.GetIsoparametricPolylines(sphere, 5, 3, Options);

        await Assert.That(lines.Length).IsEqualTo((int)native[0]);
        await Assert.That(lines.Count(line => AtPole(line.Points[0]) && AtPole(line.Points[^1]))).IsEqualTo((int)native[1]);
        await Assert.That(lines.Count(line => line.Points[^1].OffsetFrom(line.Points[0]).Length <= 1e-7)).IsEqualTo((int)native[2]);
        foreach (var point in lines.SelectMany(line => line.Points))
            await Assert.That(Math.Abs(point.OffsetFrom(default).Length - 4)).IsLessThanOrEqualTo(.041);

        static bool AtPole(Point3d point) => double.Hypot(point.X, point.Y) < 1e-6;
    }

    /// <summary>Stops at the hole trim even when both parts of the same line lie in one face chart.</summary>
    [Test]
    public async Task Should_return_separate_runs_at_a_rectangular_hole()
    {
        var outer = new Polyline3d([new(0, 0, 0), new(8, 0, 0), new(8, 6, 0), new(0, 6, 0), new(0, 0, 0)]);
        var hole = new Polyline3d([new(3, 2, 0), new(3, 4, 0), new(5, 4, 0), new(5, 2, 0), new(3, 2, 0)]);
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarFaces([outer, hole]));

        var runs = BrepTessellator.GetIsoparametricPolylines(record, 1, 1, Options);

        await Assert.That(runs.Length).IsEqualTo(4);
        foreach (var line in runs)
        {
            var first = line.Points[0];
            var last = line.Points[^1];
            var middle = first.Midpoint(last);
            await Assert.That(first.OffsetFrom(last).Length).IsEqualTo(Math.Abs(first.X - last.X) > 1 ? 3 : 2)
                .Within(1e-11);
            await Assert.That(middle.X is > 3 and < 5 && middle.Y is > 2 and < 4).IsFalse();
        }
    }

    /// <summary>Omits unmeshed faces while keeping the source face indices for the other runs.</summary>
    [Test]
    public async Task Should_only_sample_faces_with_available_triangles()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var missing = record.Faces[0] with { Surface = null, Plane = null };
        var partial = record with { Faces = record.Faces.SetItem(0, missing) };
        var lines = BrepTessellator.GetIsoparametricPolylines(partial, 1, 1, Options);
        await Assert.That(lines.Length).IsEqualTo(10);
        await Assert.That(lines.All(line => line.Face > 0)).IsTrue();
        var unavailable = record with { Faces = [.. record.Faces.Select(face => face with { Surface = null, Plane = null })] };
        await Assert.That(BrepTessellator.GetIsoparametricPolylines(unavailable, 1, 1, Options).IsEmpty).IsTrue();
    }

    /// <summary>Matches the native empty request and rejects a line count beyond its maximum.</summary>
    [Test]
    public async Task Should_enforce_the_line_count_bound()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1));
        var expected = (await Native())["isoparms-limits"];
        await Assert.That(BrepTessellator.GetIsoparametricPolylines(record, 0, 0, Options).Length).IsEqualTo((int)expected[0]);
        Func<int> tooMany = () => BrepTessellator.GetIsoparametricPolylines(record, 1025, 0, Options).Length;
        await Assert.That(expected[1]).IsEqualTo(1d);
        await Assert.That(tooMany).Throws<ArgumentOutOfRangeException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("mesh_isoparametric_lines", "TEDTOOLKIT_MESH_ISOPARAMETRIC_LINES_REFERENCE");
}
