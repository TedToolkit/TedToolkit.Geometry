using TedToolkit.Geometry.Tess;

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PoleCapTests
{
    [Test]
    public async Task Should_cover_a_run_with_two_distinct_pole_points()
    {
        var (fan, uv, ring, copies) = Fan([new(.4, 1), new(.6, 1)], [0, 1, 2, 3, 4, 5]);
        await CheckCoverage(fan!, uv, ring, copies);
        await Assert.That(fan!.Count(t => Has(t, copies[0]) && !Has(t, copies[1]))).IsEqualTo(2);
        await Assert.That(fan!.Count(t => Has(t, copies[1]) && !Has(t, copies[0]))).IsEqualTo(3);
    }

    [Test]
    public async Task Should_cover_a_pole_run_with_more_points_than_inner_ring_nodes()
    {
        var (fan, uv, ring, copies) = Fan([new(.3, 1), new(.5, 1), new(.7, 1)], [0, 2, 4, 5]);
        await CheckCoverage(fan!, uv, ring, copies);
    }

    [Test]
    public async Task Should_reject_a_fan_that_would_fold_over_the_pole_run()
    {
        var (fan, _, _, _) = Fan([new(.3, 1), new(.5, .1), new(.7, 1)], [0, 2, 4, 5]);
        await Assert.That(fan is null).IsTrue();
    }

    [Test]
    public async Task Should_require_an_inner_ring_node_for_multiple_distinct_pole_points()
    {
        Point2d[] run = [new(.4, 1), new(.6, 1)];
        int[] endpoints = [0, 5];
        var (distinct, _, _, _) = Fan(run, endpoints);
        await Assert.That(distinct is null).IsTrue();
        var (shared, uv, ring, copies) = Fan(run, endpoints, sharePole: true);
        await CheckCoverage(shared!, uv, ring, copies);
    }

    [Test]
    public async Task Should_halve_an_encroached_ring_side_only_when_both_fan_angles_can_hold()
    {
        List<Point2d> sites = [new(0, 0), new(2, 0), new(2, 2), new(0, 2), new(1, -3)];
        var positions = sites.Select(ToModel).ToList();
        int[][] loops = [[0, 1, 2, 3]];
        var mesh = PlanarTriangulation.Create(sites, loops)!;
        var original = mesh.Interior()!;
        var side = Side.Of(0, 1);
        var inside = original.Single(i => Uses(mesh.GetTriangle(i), side));
        var cap = new PoleCapLayout(loops, [new(0, 4, 1)], new() { [side] = new(0, 0) });

        var refused = cap.TryHalve(mesh, sites, positions, side, inside, ToModel, Math.PI / 7, .1);
        await Assert.That(refused is null).IsTrue();
        await Assert.That(mesh.IsConstraint(side)).IsTrue();
        await Assert.That(sites.Count).IsEqualTo(5);

        var inserted = cap.TryHalve(mesh, sites, positions, side, inside, ToModel, Math.PI / 18, .1);
        await Assert.That(inserted.HasValue).IsTrue();
        await Assert.That(sites[5]).IsEqualTo(new Point2d(1, 0));
        await Assert.That(cap.Fans.Count).IsEqualTo(2);
        await Assert.That(mesh.IsConstraint(side)).IsFalse();
        var retained = mesh.Interior()!;
        await Assert.That(retained.Length).IsEqualTo(original.Length + 1);
        foreach (var child in new[] { Side.Of(0, 5), Side.Of(5, 1) })
        {
            await Assert.That(mesh.IsConstraint(child)).IsTrue();
            await Assert.That(cap.RingSides[child].Depth).IsEqualTo(1);
            await Assert.That(cap.Fans.Count(t => Uses(t, child))).IsEqualTo(1);
            await Assert.That(retained.Count(i => Uses(mesh.GetTriangle(i), child))).IsEqualTo(1);
        }
    }

    [Test]
    public async Task Should_limit_the_ring_reach_at_the_location_of_its_pole()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10).GetFace(new(0)).Surface;
        var (u0, u1) = sphere.DomainU;
        var (v0, v1) = sphere.DomainV;
        var low = double.Lerp(v0, v1, .25);
        var high = double.Lerp(v0, v1, .75);
        Point2d[] chart = [new(u0, v0), new(u1, v0), new(u1, low), new(u1, high),
            new(u1, v1), new(u0, v1), new(u0, high), new(u0, low)];
        var held = chart.Select(p => sphere.Evaluate(p.X, p.Y)).ToArray();
        var requests = new List<(Side Side, double Fraction)>();
        var coarse = Layout(null);
        await Assert.That(coarse is not null).IsTrue();
        await Assert.That(requests.Count).IsEqualTo(0);
        var fine = Layout(p => p.Z > 9 ? 1 : double.PositiveInfinity);
        await Assert.That(fine is not null).IsTrue();
        await Assert.That(requests.Count).IsEqualTo(2);
        foreach (var (side, fraction) in requests)
        {
            var start = held[side.A];
            var end = held[side.B];
            var nearStart = start.Z > 9;
            await Assert.That(nearStart || end.Z > 9).IsTrue();
            var length = double.Hypot(double.Hypot(end.X - start.X, end.Y - start.Y), end.Z - start.Z);
            await Assert.That(length * (nearStart ? fraction : 1 - fraction)).IsEqualTo(.9).Within(1e-12);
        }

        PoleCapLayout? Layout(Func<Point3d, double>? field) => PoleCapLayout.TryCreate(sphere, [.. chart], held,
            [[0, 1, 2, 3, 4, 5, 6, 7]], 25 * Math.PI / 180, 1, 100, 128,
            (side, fraction) => requests.Add((side, fraction)), poleCandidates: null, lengthAt: field);
    }

    private static (ChartTriangle[]? Fan, Point2d[] Uv, int[] Ring, int[] Copies) Fan(Point2d[] run, int[] ring,
        bool sharePole = false)
    {
        Point2d[] uv = [.. Enumerable.Range(0, 6).Select(i => new Point2d(i / 5d, 0)), .. run];
        var held = uv.Select(ToModel).ToArray();
        var copies = Enumerable.Range(6, run.Length).ToArray();
        if (sharePole)
            held[copies[1]] = held[copies[0]];
        return (PoleCapLayout.BuildFan(copies, ring, held, new(uv)), uv, ring, copies);
    }

    private static async Task CheckCoverage(ChartTriangle[] fan, Point2d[] uv, int[] ring, int[] copies)
    {
        var sum = 0d;
        foreach (var triangle in fan)
        {
            var (a, b, c) = (uv[triangle.A], uv[triangle.B], uv[triangle.C]);
            var area = .5 * ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
            await Assert.That(area).IsGreaterThan(0);
            sum += area;
        }
        for (var i = 1; i < ring.Length; i++)
            await Assert.That(fan.Count(t => Uses(t, Side.Of(ring[i - 1], ring[i])))).IsEqualTo(1);
        var polygon = ring.Concat(copies.Reverse()).Select(i => uv[i]).ToArray();
        var expected = .5 * Math.Abs(polygon.Select((a, i) =>
        {
            var b = polygon[(i + 1) % polygon.Length];
            return a.X * b.Y - a.Y * b.X;
        }).Sum());
        await Assert.That(sum).IsEqualTo(expected).Within(1e-12);
    }

    private static bool Uses(ChartTriangle t, Side side) => Has(t, side.A) && Has(t, side.B);
    private static bool Has(ChartTriangle t, int i) => t.A == i || t.B == i || t.C == i;
    private static Point3d ToModel(Point2d p) => new(p.X, p.Y, 0);
}
