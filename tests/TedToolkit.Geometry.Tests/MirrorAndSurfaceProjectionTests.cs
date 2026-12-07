using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MirrorAndSurfaceProjectionTests
{
    private static readonly Plane3d MirrorPlane = new(new(2, -1, .5), new Vector3d(1, -1, 1).Divide(Math.Sqrt(3)));

    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    public async Task Should_reflect_geometry_and_preserve_material_through_record_round_trip(string key)
    {
        var native = await ReadReference();
        var source = key == "box" ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-1, 2, 3)), 2, 3, 4)
            : BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(1, 2, -1)), 1.5, 2);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var mirrored = BrepConverter.ToKernel(BrepOperations.Mirror(record, MirrorPlane), validateTopology: true);
        double[] counts = [mirrored.Vertices.Length, mirrored.Edges.Length, mirrored.Faces.Length,
            mirrored.Shells.Length, mirrored.Regions.Length, mirrored.CheckBrep(BrepValidationLevel.Full).IsValid ? 1 : 0];
        await Assert.That(counts.SequenceEqual(native[key + "-counts"].Take(counts.Length))).IsTrue().Because(key);
        await Assert.That(Math.Abs(mirrored.GetVolume() - native[key + "-counts"][6])).IsLessThanOrEqualTo(1e-8);
        await Assert.That(mirrored.IsManifoldSolid).IsTrue();
        await Assert.That(mirrored.Tolerance).IsEqualTo(source.Tolerance);

        var reflectedAgain = mirrored.Mirror(MirrorPlane);
        var vertices = mirrored.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        var nativeVertices = native[key + "-vertices"];
        for (var i = 0; i < vertices.Count; i++)
        {
            var original = source.GetVertex(new(i));
            var reflected = mirrored.GetVertex(new(i));
            await CheckPoint(reflectedAgain.GetVertex(new(i)).Point, original.Point, 1e-10);
            await Assert.That(reflected.Tolerance).IsEqualTo(original.Tolerance);
        }
        for (var i = 0; i < nativeVertices.Length; i += 3)
        {
            var expected = ReadPoint(nativeVertices, i);
            var match = vertices.FindIndex(vertex => Distance(vertex, expected) <= 1e-10);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because(key);
            vertices.RemoveAt(match);
        }

        var edges = mirrored.Edges.ToArray().ToList();
        var nativeEdges = native[key + "-edges"];
        for (var i = 0; i < mirrored.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            await Assert.That(mirrored.GetEdge(id).Tolerance).IsEqualTo(source.GetEdge(id).Tolerance);
            var original = source.GetRadialEdgeUses(id).ToArray();
            var reversed = mirrored.GetRadialEdgeUses(id).ToArray();
            await Assert.That(reversed.Length).IsEqualTo(original.Length);
            if (original.Length > 0)
            {
                var anchor = Array.IndexOf(original, reversed[0]);
                await Assert.That(anchor).IsGreaterThanOrEqualTo(0);
                for (var use = 0; use < original.Length; use++)
                    await Assert.That(reversed[use]).IsEqualTo(original[(anchor - use + original.Length) % original.Length]);
            }
        }
        for (var i = 0; i < nativeEdges.Length; i += 15)
        {
            var samples = Enumerable.Range(0, 5).Select(j => ReadPoint(nativeEdges, i + 3 * j)).ToArray();
            var match = edges.FindIndex(edge => Matches(edge, samples, false) || Matches(edge, samples, true));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"{key} edge {i / 15}");
            edges.RemoveAt(match);
        }
    }

    [Test]
    public async Task Should_reject_invalid_mirror_planes()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        await Assert.That(() => box.Mirror(default)).Throws<ArgumentException>();
        await Assert.That(() => box.Mirror(new(new(double.NaN, 0, 0), new(0, 0, 1)))).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("line")]
    [Arguments("clipped")]
    [Arguments("miss")]
    [Arguments("rational")]
    [Arguments("ruled")]
    public async Task Should_match_pinned_projection_and_keep_the_uv_and_spatial_splines_paired(string key)
    {
        var native = await ReadReference();
        var surface = BSplineSurface.CreateBilinear(default, new(1, 0, 0), new(0, 1, 0), new(1, 1, key == "ruled" ? .2 : 0));
        var curve = key switch
        {
            "line" => Line(new(.15, .25, 2), new(.85, .75, 3)),
            "clipped" => Line(new(-.2, .3, .5), new(1.2, .7, .5)),
            "miss" => Line(new(-.8, .2, .1), new(-.3, .8, .1)),
            "rational" => new BSplineCurve(2, [new(.15, .2, .1), new(.3, .8, .1), new(.85, .75, .1)],
                [2, 2, 2, 6, 6, 6], [1, .5, 1]),
            "ruled" => Line(new(.1, .4, .008), new(.9, .4, .072)),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        const double fitTolerance = 1e-5;
        var traces = surface.ProjectCurve(curve);
        var records = SurfaceOperations.ProjectCurve((SplineSurfaceRecord)SurfaceConverter.ToRecord(surface),
            (SplineCurveRecord)CurveConverter.ToRecord(curve), fitTolerance);
        var expected = native[$"projection-{key}"];
        await Assert.That(traces.Length).IsEqualTo((int)expected[0]).Because(key);
        await Assert.That(records.Length).IsEqualTo(traces.Length).Because(key);
        for (var i = 0; i < traces.Length; i++)
        {
            await Assert.That(traces[i].SpatialSpline).IsNull();
            var lift = (BSplineCurve)CurveConverter.ToKernel(records[i].SpatialSpline!);
            var uv = (BSplineCurve)CurveConverter.ToKernel(records[i].ParameterCurve);
            var offset = 1 + 34 * i;
            await Assert.That(Math.Abs(uv.DomainStart - expected[offset])).IsLessThanOrEqualTo(1e-9);
            await Assert.That(Math.Abs(uv.DomainEnd - expected[offset + 1])).IsLessThanOrEqualTo(1e-9);
            await Assert.That(lift.DomainStart).IsEqualTo(uv.DomainStart);
            await Assert.That(lift.DomainEnd).IsEqualTo(uv.DomainEnd);
            for (var j = 0; j <= 4; j++)
            {
                var t = double.Lerp(uv.DomainStart, uv.DomainEnd, j / 4d);
                await CheckPoint(uv.Evaluate(t), ReadPoint(expected, offset + 2 + 3 * j), fitTolerance);
                await CheckPoint(lift.Evaluate(t), ReadPoint(expected, offset + 19 + 3 * j), fitTolerance);
                await CheckPoint(lift.Evaluate(t), traces[i].Trace.Evaluate(t), fitTolerance);
            }
        }
    }

    [Test]
    public async Task Should_reject_invalid_projection_inputs_before_tracing()
    {
        var surface = BSplineSurface.CreateBilinear(default, new(1, 0, 0), new(0, 1, 0), new(1, 1, 0));
        await Assert.That(() => surface.ProjectCurve(null!)).Throws<ArgumentNullException>();
        await Assert.That(() => surface.ProjectCurve(Line(new(.2, .2, 1), new(.8, .8, 1)), double.NaN))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve Line(Point3d first, Point3d second) => new(1, [first, second], [2, 2, 6, 6]);

    private static bool Matches(BrepEdge edge, Point3d[] samples, bool reverse) => Enumerable.Range(0, 5).All(i =>
        Distance(edge.Curve.Evaluate(edge.Interval.Evaluate((reverse ? 4 - i : i) / 4d)), samples[i]) <= 1e-9);

    private static Point3d ReadPoint(double[] values, int offset) => new(values[offset], values[offset + 1], values[offset + 2]);

    private static double Distance(Point3d first, Point3d second) => first.OffsetFrom(second).Length;

    private static async Task CheckPoint(Point3d actual, Point3d expected, double tolerance) =>
        await Assert.That(Distance(actual, expected)).IsLessThanOrEqualTo(tolerance).Because($"expected {expected}, got {actual}");

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() => SolidCoreReference.ReadObservations(
        "mirror_and_surface_projection", "TEDTOOLKIT_MIRROR_AND_SURFACE_PROJECTION_REFERENCE");
}
