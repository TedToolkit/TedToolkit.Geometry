using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class TopologyTests
{
    private static readonly FrameRecord Placed = new(new(4, -3, 5), new(1, 0, 0), new(0, .8, .6));
    private static readonly FrameRecord XY = new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Compares the portable supporting curve and samples both ends of the seam-local construction.</summary>
    [Test]
    [Arguments("line")]
    [Arguments("arc")]
    [Arguments("arc-backwards")]
    [Arguments("conic")]
    [Arguments("bezier-nine")]
    public async Task Should_lift_exact_spatial_curves_and_preserve_traversal(string name)
    {
        var segment = LiftFixture(name);
        var portable = PlanarProfileOperations.LiftSegment(segment, Placed, -1.25);
        var roundtrip = JsonSerializer.Deserialize<PlacedProfileCurveRecord>(JsonSerializer.Serialize(portable))!;
        var expected = (await CurvatureSampleReference.Read())[$"profile-lift-{name}"];
        var coordinates = new List<double>();
        switch (roundtrip.Curve)
        {
            case SegmentRecord line:
                coordinates.AddRange([0, line.Start.X, line.Start.Y, line.Start.Z, line.End.X, line.End.Y, line.End.Z]);
                await Assert.That(roundtrip.Interval).IsEqualTo(new TrimIntervalRecord(0, 1));
                break;
            case CircleRecord circle:
                var x = new Vector3d(circle.XAxis.X, circle.XAxis.Y, circle.XAxis.Z);
                var y = new Vector3d(circle.YAxis.X, circle.YAxis.Y, circle.YAxis.Z);
                var axis = x.Cross(y);
                coordinates.AddRange([1, circle.Center.X, circle.Center.Y, circle.Center.Z, axis.X, axis.Y, axis.Z,
                    x.X, x.Y, x.Z, circle.Radius, roundtrip.Interval.Start, roundtrip.Interval.End]);
                break;
            case SplineCurveRecord spline:
                coordinates.AddRange([2, spline.Degree]);
                for (var i = 0; i < spline.Controls.Length; i++)
                {
                    var p = spline.Controls[i];
                    coordinates.AddRange([p.X, p.Y, p.Z, spline.Weights.IsDefaultOrEmpty ? 1 : spline.Weights[i]]);
                }
                coordinates.AddRange(spline.Knots);
                break;
            default:
                throw new InvalidOperationException("Unexpected placed curve definition.");
        }
        await Assert.That(coordinates.Count + 6).IsEqualTo(expected.Length);
        for (var i = 0; i < coordinates.Count; i++)
            await Near(coordinates[i], expected[i], 2e-14);

        var frame = FrameConverter.ToKernel(Placed);
        var geometry = PlanarProfileConverter.ToKernel(segment);
        var built = PlanarProfilePlacement.LiftForTopology(geometry, frame, -1.25);
        await Compare(built.Curve.Evaluate(built.Interval.Min), expected, coordinates.Count);
        await Compare(built.Curve.Evaluate(built.Interval.Max), expected, coordinates.Count + 3);
        if (segment is ProfileArcRecord)
            await Assert.That(built.Interval.Min).IsEqualTo(0);
        var support = CurveConverter.ToKernel(roundtrip.Curve);
        foreach (var fraction in new[] { 0d, .17, .5, .9, 1d })
        {
            var param = roundtrip.Interval.Start + fraction * (roundtrip.Interval.End - roundtrip.Interval.Start);
            var expectedPoint = frame.EvaluatePlane(geometry.Evaluate(fraction)).Along(frame.ZAxis, -1.25);
            await Assert.That(support.Evaluate(param).OffsetFrom(expectedPoint).Length).IsLessThan(3e-13);
        }
    }

    /// <summary>Compares short, near-full, overfull and clockwise arc admission and their constructed endpoints.</summary>
    [Test]
    public async Task Should_apply_the_native_arc_window_at_the_zone_tolerance()
    {
        const double radius = 8;
        const double zone = 1e-5;
        var native = (await CurvatureSampleReference.Read())["profile-lift-arc-window"];
        var (min, max) = PlanarProfileTopology.GetArcSweepLimits(radius, zone);
        await Near(min, native[0], 2e-15);
        await Near(max, native[1], 2e-15);
        var offset = 2;
        foreach (var sweep in new[] { min * .9, min * 1.1, Math.Tau - 2 * zone / radius, Math.Tau - .5 * zone / radius,
                     Math.Tau + .5 * zone / radius, Math.Tau + 2 * zone / radius, -(Math.Tau - .5 * zone / radius), -Math.PI / 3 })
        {
            var arc = new ProfileArc(new(2, 1), radius, .5, sweep);
            if (native[offset++] == 0)
            {
                await Assert.That(() => PlanarProfilePlacement.LiftForTopology(arc, Frame3d.Identity, .5, zone)).Throws<ArgumentException>();
                continue;
            }
            var placed = PlanarProfilePlacement.LiftForTopology(arc, Frame3d.Identity, .5, zone);
            await Compare(placed.Curve.Evaluate(placed.Interval.Min), native, offset);
            await Compare(placed.Curve.Evaluate(placed.Interval.Max), native, offset + 3);
            if (Math.Abs(Math.Abs(sweep) - Math.Tau) <= zone / radius)
                await Assert.That(placed.Interval.Length).IsEqualTo(Math.Tau);
            offset += 6;
        }
        await Assert.That(offset).IsEqualTo(native.Length);
    }

    /// <summary>Compares clockwise and counterclockwise ray decisions and the first topology admission failure.</summary>
    [Test]
    public async Task Should_match_profile_admission_and_ray_sweep_decisions()
    {
        var native = await CurvatureSampleReference.Read();
        var expected = native["profile-ray-sweep"];
        var rays = new (Point2d Center, Point2d First, Point2d Last)[]
        {
            (default, new(-1, 1e-8), new(-1, -1e-8)), (new(1, 1), new(2, 1), new(4, 1)),
            (new(1, 1), new(2, 1), new(1, -2)),
        };
        for (var i = 0; i < rays.Length; i++)
        {
            var (center, first, last) = rays[i];
            await Assert.That(PlanarProfileTopology.TryGetCounterclockwiseSweep(center, first, last, out var sweep)).IsTrue();
            await Near(sweep, expected[i], 2e-15);
        }
        await Assert.That(PlanarProfileTopology.TryGetCounterclockwiseSweep(new(1, 1), new(1, 1), new(2, 1), out _))
            .IsEqualTo(expected[3] == 0);

        PlanarProfileLoop[] loops =
        [
            PlanarProfileConverter.ToKernel(Rect(0, 0, 2, 1)), new([]), new([new ProfileLine(default, new(3, 2))]),
            new([new ProfileLine(default, default)]), new([new ProfileArc(default, 8, 0, Math.Tau - 2e-5 / 8)]),
            new([new ProfileConic(default, new(1, 2), new(2, 0), 0)]), new([new ProfileLine(default, new(1e9, 0))]),
            new([.. Enumerable.Repeat<PlanarProfileSegment>(new ProfileLine(default, new(1, 0)), 8193)]),
        ];
        for (var i = 0; i < loops.Length; i++)
        {
            var refusal = PlanarProfileTopology.GetRefusal([new(loops[i])], 1e-7, 1e-5);
            await Assert.That(refusal is { } reason ? (int)reason + 1 : 0).IsEqualTo((int)native["profile-topology-admission"][i]);
        }
    }

    /// <summary>Checks the split at a repeated vertex and the output order and winding of material and holes.</summary>
    [Test]
    public async Task Should_split_touching_loops_and_preserve_the_material_partition()
    {
        var region = new PlanarProfileRegionRecord(Polygon([new(0, 0), new(3, 0), new(3, 3), new(0, 3),
            new(0, 0), new(-2, 0), new(-2, -2), new(0, -2)]), [Rect(.5, .5, 1, 1)]);
        var expected = (await CurvatureSampleReference.Read())["profile-topology-split"];
        var prepared = PlanarProfileOperations.PrepareTopologyLoops(region, 1e-7);
        await Assert.That(prepared.Material.Length).IsEqualTo((int)expected[0]);
        await Assert.That(prepared.Holes.Length).IsEqualTo((int)expected[1]);
        var offset = 2;
        foreach (var record in prepared.Material.Concat(prepared.Holes))
        {
            var loop = PlanarProfileConverter.ToKernel(record);
            var area = loop.GetSignedArea();
            await Assert.That(loop.IsClosed(1e-13)).IsTrue();
            await Assert.That(area.Value > area.ErrorBound).IsTrue();
            await Near(area.Value, expected[offset++], 2e-14);
            await Assert.That(loop.Segments.Length).IsEqualTo((int)expected[offset++]);
            foreach (var piece in loop.Segments)
            {
                await Near(piece.Start.X, expected[offset++], 2e-14);
                await Near(piece.Start.Y, expected[offset++], 2e-14);
            }
        }
        await Assert.That(offset).IsEqualTo(expected.Length);
    }

    /// <summary>Compares capped topology and body measures after the placed profile and B-rep are serialized.</summary>
    [Test]
    [Arguments("tilted-box")]
    [Arguments("annulus")]
    [Arguments("semicircle")]
    [Arguments("rational")]
    public async Task Should_extrude_the_region_and_keep_its_cap_holes(string name)
    {
        var (region, frame, low, high) = PrismFixture(name);
        var record = PlanarProfileOperations.ExtrudeRegion(region, frame, low, high);
        var rebuilt = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        rebuilt.ValidateTopology();
        var body = BrepConverter.ToKernel(rebuilt);
        var expected = (await CurvatureSampleReference.Read())[$"profile-prism-{name}"];
        await Near(body.GetSurfaceArea(1e-7), expected[0], 5e-7);
        await Near(body.GetVolume(1e-7), expected[1], 5e-7);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[4]);
        await Assert.That(body.GetMaterialCensus().SolidCount).IsEqualTo((int)expected[5]);
        await Assert.That(rebuilt.Faces.Sum(face => Math.Max(0, face.Loops.Length - 1))).IsEqualTo((int)expected[6]);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var crossSection = PlanarProfileOperations.GetSignedArea(region);
        await Near(body.GetVolume(1e-7), crossSection.Value * (high - low), 3e-8);
        var plane = FrameConverter.ToKernel(frame);
        var levels = body.Vertices.ToArray().Select(vertex => plane.ToLocal(vertex.Point).Z).ToArray();
        await Near(levels.Min(), low, 3e-13);
        await Near(levels.Max(), high, 3e-13);
    }

    /// <summary>Checks invalid sweep data and four probe positions about the symmetric gap.</summary>
    [Test]
    public async Task Should_refuse_invalid_prisms_and_keep_symmetric_wing_offsets()
    {
        var native = await CurvatureSampleReference.Read();
        var (region, frame, _, _) = PrismFixture("tilted-box");
        await Assert.That(native["profile-prism-refusals"].All(flag => flag == 1)).IsTrue();
        await Assert.That(() => PlanarProfileOperations.ExtrudeRegion(region, frame, 2, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => PlanarProfileOperations.ExtrudeRegion(region, XY with { XAxis = new(1.00001, 0, 0) }, 1, 2))
            .Throws<ArgumentException>();
        var (positive, negative) = BrepPrimitives.GetSymmetricPrismIntervals(-2, 4);
        var probes = BrepPrimitives.GetSymmetricPrismProbePoints(new(2, 3, -4), new(0, 0, 1), -2, -8, .3);
        var expected = native["profile-prism-symmetric"];
        await Assert.That(new[] { positive.Min, positive.Max, negative.Min, negative.Max }.SequenceEqual(expected.Take(4))).IsTrue();
        await Compare(probes.PositiveNear, expected, 4);
        await Compare(probes.PositiveMiddle, expected, 7);
        await Compare(probes.NegativeNear, expected, 10);
        await Compare(probes.NegativeMiddle, expected, 13);
    }

    private static ProfileSegmentRecord LiftFixture(string name) => name switch
    {
        "line" => new ProfileLineRecord(new(1, 2), new(3, -1)),
        "arc" => new ProfileArcRecord(new(2, -1), 3.5, .7, 2.1),
        "arc-backwards" => new ProfileArcRecord(new(2, -1), 3.5, .7, -2.1),
        "conic" => new ProfileConicRecord(new(1, 0), new(1, 1), new(0, 1), .8),
        "bezier-nine" => new ProfileBezierRecord([.. Enumerable.Range(0, 10).Select(i => new Coordinate2(i * .125, i % 3))]),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static (PlanarProfileRegionRecord Region, FrameRecord Frame, double Lo, double Hi) PrismFixture(string name) => name switch
    {
        "tilted-box" => (new(Rect(0, 0, 4, 3), []), Placed, -1, 2),
        "annulus" => (new(Circle(3, .4, Math.Tau), [Circle(1, -.3, -Math.Tau)]), XY, -.5, 2.5),
        "semicircle" => (new(new([new ProfileArcRecord(default, 2, 0, Math.PI), new ProfileLineRecord(new(-2, 0), new(2, 0))]), []), XY, 1, 3),
        "rational" => (new(new([new ProfileLineRecord(new(-2, 0), new(2, 0)), new ProfileConicRecord(new(2, 0), new(0, 3), new(-2, 0), .7)]), []), XY, -1, 1.5),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static PlanarProfileLoopRecord Circle(double radius, double start, double sweep) =>
        new([new ProfileArcRecord(default, radius, start, sweep)]);

    private static PlanarProfileLoopRecord Rect(double x0, double y0, double x1, double y1) =>
        Polygon([new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)]);

    private static PlanarProfileLoopRecord Polygon(Coordinate2[] corners) =>
        new([.. corners.Select((start, i) => (ProfileSegmentRecord)new ProfileLineRecord(start, corners[(i + 1) % corners.Length]))]);

    private static async Task Compare(Point3d point, double[] expected, int offset)
    {
        await Near(point.X, expected[offset], 2e-11);
        await Near(point.Y, expected[offset + 1], 2e-11);
        await Near(point.Z, expected[offset + 2], 2e-11);
    }

    private static async Task Near(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThan(tolerance * (1 + Math.Abs(expected)));
}
