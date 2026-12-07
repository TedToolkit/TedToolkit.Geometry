using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CreasedSurfaceTrimTests
{
    [Test]
    [Arguments("u-crossing", true, false, false)]
    [Arguments("v-crossing", false, false, false)]
    [Arguments("u-miss", true, true, false)]
    [Arguments("u-hole-left", true, false, true)]
    public async Task Should_build_the_same_separate_crease_patches_as_solidcore(string name, bool alongU, bool miss, bool hole)
    {
        var native = await ReadNative();
        var counts = native[$"{name}-inserted"];
        var crease = native[$"{name}-crease"];
        var outer = Outer(alongU, miss);
        var record = hole ? BrepOperations.CreateTrimmedSurfaceSheet(Support(alongU), [outer, Hole(alongU, .2, .4)])
            : BrepOperations.CreateTrimmedSurfaceSheet(Support(alongU), [outer]);
        var body = await CheckSheet(record);
        await Assert.That(body.Faces.Length).IsEqualTo((int)counts[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)counts[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)counts[2]);
        await Assert.That(Enumerable.Range(0, body.Edges.Length).Count(i => body.IsLaminaEdge(new(i)))).IsEqualTo((int)counts[3]);
        var (shared, rims, length) = ReadCrease(body, alongU);
        await Assert.That(shared).IsEqualTo((int)crease[0]);
        await Assert.That(rims).IsEqualTo((int)crease[1]);
        await Assert.That(length).IsEqualTo(crease[2]).Within(2e-8);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(counts[6]).Within(2e-7);
        await CheckPatchCharts(body, alongU, miss);
    }

    [Test]
    public async Task Should_keep_the_whole_trim_when_only_its_control_hull_crosses_the_crease()
    {
        var native = await SolidCoreReference.ReadObservations("trim_curve_loops", "TEDTOOLKIT_TRIM_CURVE_LOOPS_REFERENCE");
        var expected = native["crease-control-hull"];
        var corners = new[] { Above(.8, .2), Above(.9, .2), Above(.9, .8), Above(.8, .8) };
        var bowed = new BSplineCurve(2, [corners[3], Above(.3, .5), corners[0]], [0, 0, 0, 1, 1, 1]);
        await Assert.That(bowed.ControlPoints[1].X).IsLessThan(.5);
        await Assert.That(bowed.Evaluate(.5).X).IsEqualTo(.55).Within(1e-12);
        ImmutableArray<CurveRecord> boundary =
        [
            CurveConverter.ToRecord(new LineSegment3d(corners[0], corners[1])),
            CurveConverter.ToRecord(new LineSegment3d(corners[1], corners[2])),
            CurveConverter.ToRecord(new LineSegment3d(corners[2], corners[3])),
            CurveConverter.ToRecord(bowed),
        ];
        var record = BrepOperations.CreateTrimmedSurfaceSheet(Support(alongU: true), [boundary]);
        var result = await CheckSheet(record);
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.GetFace(new(0)).Surface.DomainU).IsEqualTo((.5, 1d));
        var area = result.GetSurfaceArea(1e-8);
        await Assert.That(area).IsEqualTo(expected[3]).Within(2e-7);
        await Assert.That(area).IsEqualTo(.16 * Math.Sqrt(5)).Within(2e-7);

        static Point3d Above(double u, double v) => new(u, v, 2 * (u - .5));
    }

    [Test]
    public async Task Should_keep_the_correct_hole_when_it_crosses_a_crease()
    {
        var native = await ReadNative();
        var record = BrepOperations.CreateTrimmedSurfaceSheet(Support(true), [Outer(true, false), Hole(true, .35, .65)]);
        var body = await CheckSheet(record);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native["u-holed-inserted"][0]);
        await Assert.That(body.Edges.Length).IsEqualTo(16);
        await Assert.That(body.Vertices.Length).IsEqualTo(16);
        await CheckPatchCharts(body, alongU: true, miss: false);
        var (shared, rims, length) = ReadCrease(body, alongU: true);
        await Assert.That(shared).IsEqualTo(0);
        await Assert.That(rims).IsEqualTo(4);
        await Assert.That(length).IsEqualTo(.8).Within(1e-8);
        var area = .235 * (1 + Math.Sqrt(5));
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-7);
        await Assert.That(Math.Abs(native["u-holed-inserted"][6] - area)).IsGreaterThan(.08);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var u = body.GetFace(face).Surface.DomainU.End == .5 ? .4 : .6;
            await Assert.That(body.ClassifyFaceUv(face, new(u, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("creased_surface_trims", "TEDTOOLKIT_CREASED_SURFACE_TRIMS_REFERENCE");

    private static async Task<Brep> CheckSheet(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var validity = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validity.IsValid).IsTrue().Because(string.Join(", ", validity.Findings.ToArray()));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02));
        await Assert.That(mesh.GetFacesWithTriangles(body.Faces.Length).All(covered => covered)).IsTrue();
        return body;
    }

    private static async Task CheckPatchCharts(Brep body, bool alongU, bool miss)
    {
        var ranges = body.Faces.ToArray().Select(face => alongU ? face.Surface.DomainU : face.Surface.DomainV)
            .OrderBy(range => range.Start).ToArray();
        await Assert.That(ranges[0]).IsEqualTo((0d, .5));
        if (!miss)
            await Assert.That(ranges[1]).IsEqualTo((.5, 1d));
    }

    private static (int Shared, int Count, double Length) ReadCrease(Brep body, bool alongU)
    {
        var shared = 0;
        var count = 0;
        var length = 0d;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (body.GetRadialEdgeUses(id).Length == 2)
                shared++;
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            if (Math.Abs((alongU ? a.X : a.Y) - .5) < 1e-8 && Math.Abs((alongU ? b.X : b.Y) - .5) < 1e-8)
            {
                count++;
                length += b.OffsetFrom(a).Length;
            }
        }
        return (shared, count, length);
    }

    private static SplineSurfaceRecord Support(bool alongU)
    {
        ImmutableArray<double> linear = [0, 0, 1, 1];
        ImmutableArray<double> folded = [0, 0, .5, 1, 1];
        double[] span = [0, 1];
        double[] breaks = [0, .5, 1];
        var uSites = alongU ? breaks : span;
        var vSites = alongU ? span : breaks;
        return new(1, 1, [.. uSites.SelectMany(u => vSites.Select(v =>
        {
            var point = Point(u, v, alongU);
            return new Coordinate3(point.X, point.Y, point.Z);
        }))], alongU ? folded : linear, alongU ? linear : folded, []);
    }

    private static ImmutableArray<CurveRecord> Outer(bool alongU, bool miss)
    {
        var upper = miss ? .4 : .9;
        return Boundary(alongU, [(.1, .15), (upper, .15), (upper, .85), (.1, .85)]);
    }

    private static ImmutableArray<CurveRecord> Hole(bool alongU, double first, double last) =>
        Boundary(alongU, [(first, .35), (first, .65), (last, .65), (last, .35)]);

    private static ImmutableArray<CurveRecord> Boundary(bool alongU, (double U, double V)[] sites) =>
        [.. Enumerable.Range(0, sites.Length).Select(i =>
        {
            var (u, v) = sites[i];
            var (s, t) = sites[(i + 1) % sites.Length];
            var start = Point(u, v, alongU);
            var end = Point(s, t, alongU);
            var (a, b) = alongU ? (u, s) : (v, t);
            if ((a - .5) * (b - .5) >= 0)
                return CurveConverter.ToRecord(new LineSegment3d(start, end));
            var f = (.5 - a) / (b - a);
            var middle = Point(double.Lerp(u, s, f), double.Lerp(v, t, f), alongU);
            return CurveConverter.ToRecord(new BSplineCurve(1, [start, middle, end], [0, 0, f, 1, 1]));
        })];

    private static Point3d Point(double u, double v, bool alongU) => new(u, v, 2 * Math.Max(0, (alongU ? u : v) - .5));
}
