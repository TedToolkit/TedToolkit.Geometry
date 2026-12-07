using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolarChartTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_open_both_poles_of_a_sphere_that_retraces_one_meridian(bool startAtNorth)
    {
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 10));
        var loop = sphere.Loops[0];
        var uses = loop.Trims.Where(trim => trim.Edge.HasValue).ToArray();
        if (startAtNorth)
            Array.Reverse(uses);
        var sameMeridian = uses.Single(trim => trim.IsReversed).ParameterCurve;
        var record = sphere with { Loops = [loop with { Trims = [.. uses.Select(trim => trim with { ParameterCurve = sameMeridian })] }] };
        record.ValidateTopology();

        var mesh = BrepTessellator.TessellateAll(record, Settings(.01));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        var native = (await ReadSolidCore())["retraced-sphere"];
        await Assert.That(geometry.OpenEdges).IsEqualTo((int)native[2]);
        await Assert.That(geometry.OpenEdges).IsEqualTo(0);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Euler).IsEqualTo(2);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(4);
        await Assert.That(geometry.Volume).IsEqualTo(native[6]).Within(12);
        await CheckMeridian(mesh, edge: 0);
        await CheckPoles(mesh, 5, -10, 10);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_open_one_retraced_pole_and_keep_the_hemisphere_rim(bool startAtPole)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
        var support = sphere.GetFace(new(0)).Surface;
        var (u0, u1) = support.DomainU;
        var (v0, v1) = support.DomainV;
        var mid = double.Lerp(v0, v1, .5);
        var face = BrepConverter.ToRecord(sphere).Faces[0];
        var rim = support.CreateIsoCurveAtV(mid);
        var meridian = support.CreateIsoCurveAtU(u0, new(mid, v1));
        var rimTrim = new TrimRecord(0, null, false, new SegmentRecord(new(u0, mid, 0), new(u1, mid, 0)));
        var seamTrim = new TrimRecord(1, null, false, new SegmentRecord(new(u0, mid, 0), new(u0, v1, 0)));
        var back = seamTrim with { IsReversed = true };
        var loop = new LoopRecord(startAtPole ? [back, rimTrim, seamTrim] : [rimTrim, seamTrim, back]);
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [new(At(support.Evaluate(u0, mid)), null), new(At(support.Evaluate(u0, v1)), null)],
            [new(Spline(rim), u0, u1, 0, 0, false, null), new(Spline(meridian), mid, v1, 0, 1, false, null)],
            [loop], [face with { Loops = [0] }], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology();

        var mesh = BrepTessellator.TessellateAll(record, Settings(.02));
        var native = (await ReadSolidCore())["retraced-hemisphere"];
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices[0].Length - 1);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Euler).IsEqualTo((int)native[4]);
        await Assert.That(geometry.Euler).IsEqualTo(1);
        await Assert.That(geometry.Area).IsEqualTo(native[5]).Within(2);
        await Assert.That(geometry.Area).IsEqualTo(200 * Math.PI).Within(2);
        await Assert.That(mesh.Vertices.Min(point => point.Z)).IsGreaterThanOrEqualTo(-1e-12);
        await CheckMeridian(mesh, edge: 1);
        await CheckPoles(mesh, 5, 10);
    }

    [Test]
    public async Task Should_keep_the_authored_width_between_two_distinct_meridians()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
        var support = sphere.GetFace(new(0)).Surface;
        var (u0, u1) = support.DomainU;
        var (v0, v1) = support.DomainV;
        var quarter = double.Lerp(u0, u1, .25);
        var face = BrepConverter.ToRecord(sphere).Faces[0];
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [new(At(support.Evaluate(u0, v0)), null), new(At(support.Evaluate(u0, v1)), null)],
            [Edge(quarter), Edge(u0)], [new([Trim(0, quarter, false), Trim(1, u0, true)])],
            [face with { Loops = [0] }], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology();

        var mesh = BrepTessellator.TessellateAll(record, Settings(.02));
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Euler).IsEqualTo(1);
        await Assert.That(geometry.Area).IsEqualTo(100 * Math.PI).Within(1);
        await Assert.That(mesh.Vertices.All(point => point.X >= -1e-12 && point.Y >= -1e-12)).IsTrue();
        await CheckPoles(mesh, 3, -10, 10);

        EdgeRecord Edge(double u) => new(Spline(support.CreateIsoCurveAtU(u)), v0, v1, 0, 1, false, null);
        TrimRecord Trim(int edge, double u, bool reverse) => new(edge, null, reverse,
            new SegmentRecord(new(u, v0, 0), new(u, v1, 0)));
    }

    private static async Task CheckMeridian(BrepMesh mesh, int edge)
    {
        var seam = mesh.EdgeVertices[edge];
        for (var i = 1; i < seam.Length; i++)
        {
            var a = seam[i - 1];
            var b = seam[i];
            await Assert.That(mesh.Triangles.Count(t => Contains(t, a) && Contains(t, b))).IsEqualTo(2).Because($"meridian span {i}");
        }

        static bool Contains(MeshTriangle t, int i) => t.A == i || t.B == i || t.C == i;
    }

    private static async Task CheckPoles(BrepMesh mesh, int minimumTriangles, params double[] heights)
    {
        foreach (var z in heights)
        {
            var poles = Enumerable.Range(0, mesh.Vertices.Length).Where(i => Math.Abs(mesh.Vertices[i].Z - z) < 1e-10).ToArray();
            await Assert.That(poles.Length).IsEqualTo(1);
            var pole = poles.Single();
            await Assert.That(mesh.TopologicalVertices.Contains(pole)).IsTrue();
            await Assert.That(mesh.Triangles.Count(t => t.A == pole || t.B == pole || t.C == pole)).IsGreaterThanOrEqualTo(minimumTriangles);
        }
    }

    private static BrepTessellationOptions Settings(double chord) => new(chord, maximumEdgeLength: 2)
    {
        MinimumTriangleAngleRadians = 25 * Math.PI / 180,
    };

    private static Coordinate3 At(Point3d p) => new(p.X, p.Y, p.Z);

    private static SplineCurveRecord Spline(BSplineCurve c) => new(c.Degree, [.. c.ControlPoints.ToArray().Select(At)], [.. c.Knots], [.. c.Weights]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");
}
