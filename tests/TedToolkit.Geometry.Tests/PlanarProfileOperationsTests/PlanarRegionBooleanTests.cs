using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class PlanarRegionBooleanTests
{
    private static readonly FrameRecord XY = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord Placed = new(new(4, -3, 5), XY.XAxis, new(0, .8, .6));

    [Test]
    [Arguments("overlap-union")]
    [Arguments("overlap-intersection")]
    [Arguments("shared-edge-difference")]
    [Arguments("coincident")]
    [Arguments("disjoint")]
    [Arguments("ring-and-island")]
    [Arguments("ellipse-hole")]
    [Arguments("ellipse-notch")]
    [Arguments("ellipses-union")]
    [Arguments("cubic-half")]
    [Arguments("circle-slice")]
    [Arguments("tiny-hole")]
    [Arguments("touching-corner")]
    public async Task Should_preserve_planar_material_and_exact_boundaries(string name)
    {
        var square = Rect(0, 0, 10, 10);
        var overlap = Rect(5, 0, 15, 10);
        var plate = Rect(0, 0, 100, 60);
        var ellipse = Ellipse(40, 30, 15, 8);
        var cut = Rect(0, -20, 20, 20);
        var lid = Circle(0, 0, 10);
        var (first, second, operation) = name switch
        {
            "overlap-union" => (square, overlap, PlanarBooleanOperation.Union),
            "overlap-intersection" => (square, overlap, PlanarBooleanOperation.Intersection),
            "shared-edge-difference" => (square, Rect(10, 2, 15, 8), PlanarBooleanOperation.Difference),
            "coincident" => (square, square, PlanarBooleanOperation.Intersection),
            "disjoint" => (square, Rect(11, 4, 20, 10), PlanarBooleanOperation.Intersection),
            "ring-and-island" => (Ring(), Circle(5, 5, 2), PlanarBooleanOperation.Union),
            "ellipse-hole" => (plate, ellipse, PlanarBooleanOperation.Difference),
            "ellipse-notch" => (plate, Ellipse(100, 30, 15, 8), PlanarBooleanOperation.Difference),
            "ellipses-union" => (ellipse, Ellipse(60, 30, 15, 8), PlanarBooleanOperation.Union),
            "cubic-half" => (Cubic(), cut, PlanarBooleanOperation.Intersection),
            "circle-slice" => (lid, cut, PlanarBooleanOperation.Intersection),
            "tiny-hole" => (lid, Tiny(), PlanarBooleanOperation.Difference),
            _ => (square, Rect(10, 10, 20, 20), PlanarBooleanOperation.Union),
        };

        var portable = PlanarProfileOperations.Boolean([first], [second], operation);
        var actual = new List<double> { portable.Length };
        foreach (var record in portable)
        {
            var region = PlanarProfileConverter.ToKernel(record);
            actual.AddRange([region.GetSignedArea().Value, region.Holes.Length]);
            await Assert.That(region.Outer.GetSignedArea().Value).IsGreaterThan(0);
            foreach (var loop in new[] { region.Outer }.Concat(region.Holes))
            {
                await Assert.That(loop.IsClosed(1e-7)).IsTrue();
                actual.Add(name == "circle-slice"
                    ? (loop.Segments.Any(segment => segment is ProfileArc) ? 1 : 0)
                    : loop.Segments.Count(segment => segment is ProfileConic or ProfileBezier));
            }
            foreach (var hole in region.Holes)
                await Assert.That(hole.GetSignedArea().Value).IsLessThan(0);
        }
        await Compare($"region-boolean-{name}", actual, 2e-6);

        if (name == "ellipse-notch")
        {
            var conics = PlanarProfileConverter.ToKernel(portable[0]).Outer.Segments.OfType<ProfileConic>();
            foreach (var conic in conics)
            foreach (var t in new[] { .15, .4, .75 })
            {
                var p = conic.Evaluate(t);
                var ellipseValue = Math.Pow((p.X - 100) / 15, 2) + Math.Pow((p.Y - 30) / 8, 2);
                await Assert.That(Math.Abs(ellipseValue - 1)).IsLessThan(2e-9);
            }
        }
        if (name == "cubic-half")
        {
            var bezier = PlanarProfileConverter.ToKernel(portable[0]).Outer.Segments.OfType<ProfileBezier>().Single();
            Point2d[] expected = [new(4, 0), new(4, 3), new(2, 4.5), new(0, 4.5)];
            for (var i = 0; i < expected.Length; i++)
                await Assert.That(bezier.Controls[i].DistanceTo(expected[i])).IsLessThan(1e-8);
        }
    }

    /// <summary>Reports the first arrangement checkpoint beyond a caller's limit and preserves both operands.</summary>
    [Test]
    [Arguments(0L)]
    [Arguments(1L)]
    [Arguments(12L)]
    public async Task Should_refuse_the_first_checkpoint_beyond_a_planar_boolean_work_limit(long maximumWork)
    {
        var first = Rect(0, 0, 10, 10);
        var second = Rect(5, 0, 15, 10);
        var before = JsonSerializer.Serialize(new[] { first, second });

        var refused = await Assert.That(() => PlanarProfileOperations.Boolean([first], [second],
            PlanarBooleanOperation.Union, 1e-7, CancellationToken.None, maximumWork)).Throws<PlanarBooleanWorkLimitException>();

        await Assert.That(refused?.Limit).IsEqualTo(maximumWork);
        await Assert.That(refused?.Spent).IsEqualTo((ulong)maximumWork + 1);
        await Assert.That(JsonSerializer.Serialize(new[] { first, second })).IsEqualTo(before);
    }

    /// <summary>Matches the pinned planar union and the unlimited result after a budgeted retry.</summary>
    [Test]
    public async Task Should_return_the_same_ordered_planar_boundaries_with_sufficient_work()
    {
        var first = Rect(0, 0, 10, 10);
        var second = Rect(5, 0, 15, 10);
        var before = JsonSerializer.Serialize(new[] { first, second });
        await Assert.That(() => PlanarProfileOperations.Boolean([first], [second], PlanarBooleanOperation.Union,
            1e-7, CancellationToken.None, maximumWork: 1)).Throws<PlanarBooleanWorkLimitException>();
        var unlimited = PlanarProfileOperations.Boolean([first], [second], PlanarBooleanOperation.Union);

        var bounded = PlanarProfileOperations.Boolean([first], [second], PlanarBooleanOperation.Union,
            1e-7, CancellationToken.None, maximumWork: 1000);

        await Assert.That(JsonSerializer.Serialize(bounded)).IsEqualTo(JsonSerializer.Serialize(unlimited));
        await Assert.That(JsonSerializer.Serialize(new[] { first, second })).IsEqualTo(before);
        var region = PlanarProfileConverter.ToKernel(bounded.Single());
        await Assert.That(region.Outer.IsClosed(1e-7)).IsTrue();
        await Compare("region-boolean-overlap-union", [bounded.Length, region.GetSignedArea().Value, region.Holes.Length,
            region.Outer.Segments.Count(segment => segment is ProfileConic or ProfileBezier)], 2e-6);
    }

    /// <summary>Preserves zero-work empty operands and prioritizes an already canceled token over exhaustion.</summary>
    [Test]
    public async Task Should_preserve_empty_operands_and_honor_cancellation_with_zero_work_allowed()
    {
        var square = Rect(0, 0, 10, 10);
        var overlap = Rect(5, 0, 15, 10);
        var union = PlanarProfileOperations.Boolean([], [square], PlanarBooleanOperation.Union, 1e-7, default, maximumWork: 0);
        var difference = PlanarProfileOperations.Boolean([square], [], PlanarBooleanOperation.Difference, 1e-7, default, maximumWork: 0);
        var intersection = PlanarProfileOperations.Boolean([square], [], PlanarBooleanOperation.Intersection, 1e-7, default, maximumWork: 0);
        await Assert.That(ReferenceEquals(union.Single(), square)).IsTrue();
        await Assert.That(ReferenceEquals(difference.Single(), square)).IsTrue();
        await Assert.That(intersection.IsEmpty).IsTrue();

        var token = new CancellationToken(canceled: true);
        var canceled = await Assert.That(() => PlanarProfileOperations.Boolean([square], [overlap],
            PlanarBooleanOperation.Union, 1e-7, token, maximumWork: 0)).Throws<OperationCanceledException>();
        await Assert.That(canceled?.CancellationToken).IsEqualTo(token);
        var invalid = await Assert.That(() => PlanarProfileOperations.Boolean([], [square],
            PlanarBooleanOperation.Union, 1e-7, default, maximumWork: -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalid?.ParamName).IsEqualTo("maximumWork");
    }

    [Test]
    [Arguments("overlap")]
    [Arguments("contained")]
    [Arguments("ring-and-island")]
    [Arguments("offset-ellipse")]
    [Arguments("touching-corner")]
    [Arguments("tangent-circles")]
    public async Task Should_normalize_planar_regions_before_extruding_a_manifold_compound(string name)
    {
        var square = Rect(0, 0, 10, 10);
        PlanarProfileRegionRecord[] profiles = name switch
        {
            "overlap" => [square, Rect(5, 0, 15, 10)],
            "contained" => [square, Circle(5, 5, 2)],
            "ring-and-island" => [Ring(), Circle(5, 5, 2)],
            "offset-ellipse" => [.. PlanarProfileOperations.Boolean([Rect(0, 0, 100, 60)], [Ellipse(40, 30, 15, 8)], PlanarBooleanOperation.Difference)],
            "touching-corner" => [square, Rect(10, 10, 20, 20)],
            _ => [Circle(0, 0, 5), Circle(10, 0, 5)],
        };
        var frame = name == "offset-ellipse" ? Placed : XY;
        var (lo, hi) = name == "offset-ellipse" ? (-2d, 1d) : (0d, 2d);
        var key = $"compound-prism-{name}";
        if ((await CurvatureSampleReference.Read())[key][0] == 0)
        {
            await Assert.That(() => PlanarProfileOperations.ExtrudeRegions(profiles, frame, lo, hi)).Throws<NotSupportedException>();
            return;
        }
        var record = PlanarProfileOperations.ExtrudeRegions(profiles, frame, lo, hi);
        var roundtrip = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(roundtrip, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Compare(key, [1, body.GetVolume(1e-8), body.GetMaterialCensus().SolidCount], 6e-4);
    }

    [Test]
    public async Task Should_validate_empty_operand_profiles_and_keep_the_authored_record()
    {
        var authored = Circle(2, 3, 7);
        var unchanged = PlanarProfileOperations.Boolean([], [authored], PlanarBooleanOperation.Union);
        await Assert.That(ReferenceEquals(authored, unchanged[0])).IsTrue();
        await Assert.That(PlanarProfileOperations.Boolean([], [authored], PlanarBooleanOperation.Intersection).IsEmpty).IsTrue();
        await Assert.That(PlanarProfileOperations.Boolean([], [authored], PlanarBooleanOperation.Difference).IsEmpty).IsTrue();
        var invalid = new PlanarProfileRegionRecord(new([]), []);
        await Assert.That(() => PlanarProfileOperations.Boolean([invalid], [], PlanarBooleanOperation.Union)).Throws<ArgumentException>();
        await Assert.That(() => PlanarProfileOperations.Boolean([], [], PlanarBooleanOperation.Union, 1e-10)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => PlanarProfileOperations.Boolean([], [], PlanarBooleanOperation.Union,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static PlanarProfileRegionRecord Rect(double x0, double y0, double x1, double y1)
    {
        Coordinate2[] p = [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
        return new(new([.. Enumerable.Range(0, 4).Select(i => new ProfileLineRecord(p[i], p[(i + 1) % 4]))]), []);
    }

    private static PlanarProfileRegionRecord Circle(double x, double y, double radius) =>
        new(new([new ProfileArcRecord(new(x, y), radius, 0, Math.Tau)]), []);

    private static PlanarProfileRegionRecord Ring() => Rect(0, 0, 10, 10) with
    {
        Holes = [new([new ProfileArcRecord(new(5, 5), 3, 0, -Math.Tau)])],
    };

    private static PlanarProfileRegionRecord Ellipse(double x, double y, double a, double b)
    {
        Coordinate2[] corners = [new(x + a, y), new(x, y + b), new(x - a, y), new(x, y - b)];
        return new(new([.. Enumerable.Range(0, 4).Select(i =>
        {
            var p = corners[i];
            var q = corners[(i + 1) % 4];
            return new ProfileConicRecord(p, new(p.X + q.X - x, p.Y + q.Y - y), q, Math.Sqrt(.5));
        })]), []);
    }

    private static PlanarProfileRegionRecord Cubic() =>
        new(new([new ProfileLineRecord(new(-4, 0), new(4, 0)),
            new ProfileBezierRecord([new(4, 0), new(4, 6), new(-4, 6), new(-4, 0)])]), []);

    private static PlanarProfileRegionRecord Tiny()
    {
        var angle = Math.Sqrt(2 * 10 * 1e-3) / 10;
        var (sine, cosine) = Math.SinCos(angle);
        var x = cosine * 9.9998;
        var y = sine * 9.9998;
        return Rect(x - .000025, y - .000025, x + .000025, y + .000025);
    }

    private static async Task Compare(string key, IReadOnlyList<double> actual, double tolerance)
    {
        var reference = (await CurvatureSampleReference.Read())[key];
        await Assert.That(actual.Count).IsEqualTo(reference.Length);
        for (var i = 0; i < reference.Length; i++)
            await Assert.That(Math.Abs(actual[i] - reference[i])).IsLessThan(tolerance).Because($"observation {i}");
    }
}
