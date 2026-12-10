using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativePlanarIncidentPolylineTests
{
    private static readonly Coordinate3 Corner = new(0, 1, 0);

    /// <summary>Preserves the authored break and its directed incidence on an affine sheet.</summary>
    [Test]
    [Arguments(0d, 2d, false, 2d)]
    [Arguments(.25, 1.75, true, 1.5)]
    public async Task Should_mesh_the_full_planar_region_at_three_fixed_segments(double minimum, double maximum,
        bool reverse, double expectedArea)
    {
        var record = Sheet(minimum, maximum, reverse);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.TryBoundEdgeTrimGap(new(0), 1e-9, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(1e-9);
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: 3);
        var indices = mesh.EdgeVertices[0];
        await Assert.That(indices.Length).IsEqualTo(5);
        await Assert.That(mesh.EdgeFaces[0].SequenceEqual([0])).IsTrue();
        var points = indices.Select(i => mesh.Vertices[i]).ToArray();
        var range = new ParameterInterval(minimum, maximum);
        var stations = Enumerable.Range(0, 4).Select(i => range.Evaluate(i / 3d)).Append(1d).Order();
        await Assert.That(points.SequenceEqual(stations.Select(t => PointAt(t, reverse)))).IsTrue();
        await Assert.That(points.Count(p => p == Corner)).IsEqualTo(1);

        var natural = reverse ? indices.Reverse().ToArray() : indices.ToArray();
        var directedSides = mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) }).ToLookup(side => side);
        await Assert.That(natural.Zip(natural.Skip(1)).All(side =>
            directedSides[side].Count() == 1 && !directedSides[(side.Second, side.First)].Any())).IsTrue();
        var areas = mesh.Triangles.Select(t =>
        {
            var a = mesh.Vertices[t.A];
            var b = mesh.Vertices[t.B];
            var c = mesh.Vertices[t.C];
            return ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) / 2;
        }).ToArray();
        await Assert.That(areas.All(area => area > 0)).IsTrue();
        await Assert.That(areas.Sum()).IsEqualTo(expectedArea).Within(1e-12);
    }

    /// <summary>Uses the prior fixed stations when the purportedly matching trim fails the plane lift proof.</summary>
    [Test]
    public async Task Should_keep_the_previous_sampling_for_a_mismatched_trim()
    {
        var record = Sheet(0, 2, reverse: false, liftMismatch: .125);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).TryBoundEdgeTrimGap(new(0), 1e-9, out _)).IsFalse();
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: 3);
        var indices = mesh.EdgeVertices[0];
        await Assert.That(indices.Length).IsEqualTo(4);
        await Assert.That(indices.Any(i => mesh.Vertices[i] == Corner)).IsFalse();
    }

    /// <summary>Keeps the held endpoint when its tolerance zone contains a coincident authored corner.</summary>
    [Test]
    [Arguments(.999999, 2d, false)]
    [Arguments(0d, 1.000001, true)]
    public async Task Should_keep_the_previous_sampling_when_a_held_endpoint_is_on_the_corner(double minimum, double maximum, bool reverse)
    {
        var mesh = BrepTessellator.TessellateAll(Sheet(minimum, maximum, reverse, holdStartAtCorner: true), curvedEdgeSegments: 3);
        var indices = mesh.EdgeVertices[0];
        await Assert.That(indices.Length).IsEqualTo(4);
        await Assert.That((int?)(reverse ? indices[^1] : indices[0])).IsEqualTo(mesh.TopologicalVertices[0]);
        await Assert.That(indices.Count(i => mesh.Vertices[i] == Corner)).IsEqualTo(1);
    }

    /// <summary>Keeps the previous sampling when adjacent authored corners occupy the same UV.</summary>
    [Test]
    public async Task Should_keep_the_previous_sampling_when_two_inserted_corners_share_uv()
    {
        var carrier = new PolylineRecord([new(2, 0, 0), new(1, .75, 0), Corner, new(-1e-6, 1, 0), new(-1, .75, 0), new(-2, 0, 0)]);
        var uv = new SplineCurve2dRecord(1, [new(2, 0), new(1, .75), new(0, 1), new(0, 1), new(-1, .75), new(-2, 0)],
            [0, 0, 1, 2, 3, 4, 5, 5]);
        var record = BuildSheet(0, 5, false, carrier, uv, carrier.Points[0], carrier.Points[^1]);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).TryBoundEdgeTrimGap(new(0), 2e-6, out _)).IsTrue();
        var mesh = BrepTessellator.TessellateAll(record, curvedEdgeSegments: 3);
        await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo(4);
    }

    private static BrepRecord Sheet(double minimum, double maximum, bool reverse, double liftMismatch = 0,
        bool holdStartAtCorner = false)
    {
        // Places E1 from SolidCraft's pyramid_past_a_near_pole test in a constructed planar sheet.
        var carrier = new PolylineRecord([PointAt(0, reverse), Corner, PointAt(2, reverse)]);
        var start = holdStartAtCorner ? Corner : PointAt(reverse ? maximum : minimum, reverse);
        var end = PointAt(reverse ? minimum : maximum, reverse);
        var uv = new SplineCurve2dRecord(1, [new(carrier.Points[0].X, 0), new(0, 1 - liftMismatch), new(carrier.Points[^1].X, 0)],
            [0, 0, 1, 2, 2]);
        return BuildSheet(minimum, maximum, reverse, carrier, uv, start, end);
    }

    private static BrepRecord BuildSheet(double minimum, double maximum, bool reverse, PolylineRecord carrier,
        SplineCurve2dRecord uv, Coordinate3 start, Coordinate3 end)
    {
        var bottom = new Coordinate3(0, -1, 0);
        var first = new EdgeRecord(carrier, minimum, maximum, reverse ? 1 : 0, reverse ? 0 : 1, false, null)
        {
            Uses = [new(0, 0, 0, reverse)],
        };
        var loop = new LoopRecord([
            new(0, null, reverse, uv) { ParameterInterval = new TrimIntervalRecord(minimum, maximum) },
            StraightTrim(1, end, bottom),
            StraightTrim(2, bottom, start),
        ]);
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(-2, -1, 2, 1), [0]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(start, null), new(end, null), new(bottom, null)],
            [first, new(new SegmentRecord(end, bottom), 0, 1, 1, 2, false, null),
                new(new SegmentRecord(bottom, start), 0, 1, 2, 0, false, null)],
            [loop], [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static Coordinate3 PointAt(double parameter, bool reverse) =>
        new(reverse ? parameter - 1 : 1 - parameter, parameter <= 1 ? parameter : 2 - parameter, 0);

    private static TrimRecord StraightTrim(int edge, Coordinate3 a, Coordinate3 b) =>
        new(edge, null, false, new SplineCurve2dRecord(1, [new(a.X, a.Y), new(b.X, b.Y)], [0, 0, 1, 1]));
}
