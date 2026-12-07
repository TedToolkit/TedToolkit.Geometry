using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftSectionPairingTests
{
    [Test]
    [Arguments("straight-split", 32, false)]
    [Arguments("tilted", 32, false)]
    [Arguments("back-facing", 32, false)]
    [Arguments("phase", 32, false)]
    [Arguments("carry-cubic", 32, false)]
    [Arguments("carry-conic-twice", 32, false)]
    [Arguments("curved-direct", 32, false)]
    [Arguments("circle-between", 32, false)]
    [Arguments("round-tip", 32, false)]
    [Arguments("minimum-edge", 32, false)]
    [Arguments("banded-smooth", 2500, true)]
    [Arguments("banded-corners", 4500, true)]
    public async Task Should_match_the_native_loop_correspondence_and_keep_original_indices(string key, int limit, bool banded)
    {
        var sections = Sections(key);
        var expected = (await LoftCircleMatchingTests.ReadNative())["loft-pair-" + key];
        var actual = LoftSectionMatching.Match(sections, limit);
        await Assert.That(actual.HasValue).IsTrue();
        var matched = actual!.Value;
        await LoftCircleMatchingTests.Compare(expected, LoftCircleMatchingTests.Flatten(matched, banded), key);
        await Assert.That(matched.All(section => section.Loop.IsClosed(1e-9))).IsTrue();
        await Assert.That(matched.All(section => section.Loop.Segments.Length == matched[0].Loop.Segments.Length)).IsTrue();
        for (var i = 0; i < matched.Length; i++)
        {
            var used = matched[i].SourceSegments.SelectMany(indices => indices).Distinct().Order().ToArray();
            await Assert.That(used.SequenceEqual(Enumerable.Range(0, sections[i].Loop.Segments.Length))).IsTrue();
        }
        if (banded)
            return;
        if (key is "carry-cubic" or "curved-direct")
            await Assert.That(matched[0].Loop.Segments.Any(segment => segment.Start.DistanceTo(new(20, 0)) < 1e-9)).IsTrue();
        if (key == "round-tip")
        {
            var tip = Array.FindIndex(matched[0].Loop.Segments.ToArray(), segment => segment.Start.DistanceTo(new(37, 7.5)) < 1e-9);
            await Assert.That(tip).IsGreaterThanOrEqualTo(0);
            await Assert.That(matched[1].Loop.Segments[tip].Start.DistanceTo(new(47.9, 7.5))).IsLessThanOrEqualTo(1e-9);
        }
        if (key == "minimum-edge")
        {
            var shortest = matched[1].Loop.Segments.Min(segment => segment.Start.DistanceTo(segment.End));
            await Assert.That(shortest).IsEqualTo(1e-5).Within(1e-12);
        }
        var records = sections.Select(section => new PlanarLoftSectionRecord(FrameConverter.ToSketchPlaneRecord(section.Plane),
            PlanarProfileConverter.ToRecord(section.Loop))).ToArray();
        var portable = BrepOperations.MatchLoftSections(records, limit)!.Value;
        var fromRecord = portable.Select(section => new MatchedLoftSection(PlanarProfileConverter.ToKernel(section.Loop), section.SourceSegments));
        await LoftCircleMatchingTests.Compare(expected, LoftCircleMatchingTests.Flatten(fromRecord), key + " Record");
    }

    [Test]
    public async Task Should_report_the_native_segment_limit_and_stop_when_canceled()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["loft-pair-limit"];
        await Assert.That(native.Single()).IsEqualTo(0d);
        await Assert.That(LoftSectionMatching.Match(Sections("straight-split"), 5).HasValue).IsFalse();
        await Assert.That(() => LoftSectionMatching.Match(Sections("straight-split"), 32, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_loft_mismatched_straight_profiles_without_twisting_or_losing_a_cut()
    {
        var sections = Sections("straight-split");
        var match = LoftSectionMatching.Match(sections, 32)!.Value;
        var loops = new ImmutableArray<ICurve3d>[match.Length];
        for (var i = 0; i < match.Length; i++)
        {
            var plane = sections[i].Plane;
            loops[i] = [.. match[i].Loop.Segments.Select(segment => PlanarProfilePlacement.Lift(segment, plane).Curve)];
        }
        var body = BrepPrimitives.CreateLoftWithSquareEnds(loops, 1, 1);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(40d * 20 * 30).Within(1e-7);
        var mesh = BrepTessellator.Tessellate(record);
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
    }

    private static PlanarLoftSection[] Sections(string key)
    {
        Point2d[] q = [default, new(40, 0), new(40, 20), new(0, 20)];
        var left = Polygon([.. q, new(0, 10)]);
        Point2d[] points = [q[0], q[1], new(40, 10), q[2], q[3]];
        var right = Polygon(points);
        var plain = Polygon(q);
        var half = Polygon([q[0], new(20, 0), q[1], q[2], q[3]]);
        var thirds = Polygon([q[0], new(13, 0), new(30, 0), q[1], q[2], q[3]]);
        var cubic = new PlanarProfileLoop(plain.Segments.SetItem(0, new ProfileBezier([default, default, default, q[1]])));
        var conic = new PlanarProfileLoop(plain.Segments.SetItem(0, new ProfileConic(default, new(8, -10), q[1], 2)));
        var (sin, cos) = Math.SinCos(Math.PI / 6);
        return key switch
        {
            "straight-split" => [At(0, left), At(30, right)],
            "tilted" => [At(0, left), new(Plane(new(0, cos, sin)), right)],
            "back-facing" => [At(0, left), new(Plane(new(0, -1, 0)), Polygon(Array.ConvertAll(points, p => new Point2d(p.X, -p.Y))))],
            "phase" => [At(0, left), At(30, Polygon([points[3], points[4], points[0], points[1], points[2]]))],
            "carry-cubic" => [At(0, cubic), At(10, plain), At(20, half)],
            "carry-conic-twice" => [At(0, conic), At(10, plain), At(20, thirds)],
            "curved-direct" => [At(0, cubic), At(10, half)],
            "circle-between" => [At(0, left), At(10, new([new ProfileArc(new(20, 10), 12, .7, Math.Tau)])), At(30, right)],
            "round-tip" => RoundTip(),
            "minimum-edge" => [At(0, Polygon([default, new(.004, 0), new(4000, 0), new(4000, 20), new(0, 20)])),
                At(10, Polygon([default, new(4, 0), new(4, 20), new(0, 20)]))],
            "banded-smooth" => [At(0, Smooth(0)), At(10, Smooth(379))],
            "banded-corners" => [At(0, Divided(q, [700, 300, 700, 348])), At(10, Divided(q, [300, 700, 348, 700]))],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
    }

    private static PlanarLoftSection[] RoundTip()
    {
        var tip = new Point2d(37, 7.5);
        return
        [
            At(0, new([
                new ProfileLine(default, new(25, 0)),
                Arc(new(25, 13.35), new(25, 0), tip),
                Arc(new(25, 1.65), tip, new(25, 15)),
                new ProfileLine(new(25, 15), new(0, 15)),
                new ProfileLine(new(0, 15), default),
            ])),
            At(15, new([
                new ProfileLine(new(-5, 20), new(-5, -5)),
                new ProfileLine(new(-5, -5), new(35.4, -5)),
                Arc(new(35.4, 7.5), new(35.4, -5), new(35.4, 20)),
                new ProfileLine(new(35.4, 20), new(-5, 20)),
            ])),
        ];

        static ProfileArc Arc(Point2d center, Point2d first, Point2d last)
        {
            var a = first.OffsetFrom(center);
            var b = last.OffsetFrom(center);
            var start = Math.Atan2(a.Y, a.X);
            var sweep = (Math.Atan2(b.Y, b.X) - start) % Math.Tau;
            return new(center, a.Length, start, sweep < 0 ? sweep + Math.Tau : sweep);
        }
    }

    private static PlanarProfileLoop Smooth(int phase)
    {
        const int n = 2048;
        var points = new Point2d[n];
        for (var i = 0; i < n; i++)
        {
            var angle = (i + phase) % n * Math.Tau / n;
            points[i] = new(20 * Math.Cos(angle), 13 * Math.Sin(angle));
        }
        return Polygon(points);
    }

    private static PlanarProfileLoop Divided(Point2d[] corners, int[] counts)
    {
        var points = new List<Point2d>();
        for (var i = 0; i < counts.Length; i++)
        {
            var a = corners[i];
            var vector = corners[(i + 1) % corners.Length].OffsetFrom(a);
            for (var j = 0; j < counts[i]; j++)
                points.Add(new(a.X + vector.X * ((double)j / counts[i]), a.Y + vector.Y * ((double)j / counts[i])));
        }
        return Polygon(points.ToArray());
    }

    private static PlanarProfileLoop Polygon(Point2d[] points) =>
        new([.. points.Select((p, i) => new ProfileLine(p, points[(i + 1) % points.Length]))]);

    private static PlanarLoftSection At(double z, PlanarProfileLoop loop) => new(Frame3d.Identity.Translate(new(0, 0, z)), loop);

    private static Frame3d Plane(Vector3d y) => Frame3d.TryCreate(new(0, 0, 30), new(1, 0, 0), y, out var frame)
        ? frame : throw new ArgumentException("The section plane is invalid.");
}
