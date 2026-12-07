using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftCircleMatchingTests
{
    [Test]
    [Arguments("leading-circle")]
    [Arguments("reflected-plane")]
    [Arguments("non-star-loop")]
    [Arguments("bezier-conic-lead")]
    [Arguments("point-provenance")]
    [Arguments("circle-tie")]
    [Arguments("one-circle")]
    [Arguments("overlap")]
    public async Task Should_match_the_native_winding_arc_boundaries_and_source_indices(string key)
    {
        var input = Sections(key);
        var expected = (await ReadNative())["loft-circle-" + key];
        var result = LoftSectionMatching.MatchCircular(input, 32);
        await Assert.That(result.HasValue).IsTrue();
        await Compare(expected, Flatten(result!.Value), key);
        foreach (var section in result.Value)
        {
            await Assert.That(section.Loop.IsClosed(1e-9)).IsTrue();
            await Assert.That(section.SourceSegments.All(indices => indices.Length > 0)).IsTrue();
        }

        var records = input.Select(section => new PlanarLoftSectionRecord(FrameConverter.ToSketchPlaneRecord(section.Plane),
            PlanarProfileConverter.ToRecord(section.Loop))).ToArray();
        var portable = BrepOperations.MatchCircularLoftSections(records, 32);
        await Assert.That(portable.HasValue).IsTrue();
        var json = JsonSerializer.Serialize(portable!.Value);
        var restored = JsonSerializer.Deserialize<ImmutableArray<MatchedLoftSectionRecord>>(json);
        var roundTrip = restored.Select(section => new MatchedLoftSection(PlanarProfileConverter.ToKernel(section.Loop), section.SourceSegments));
        await Compare(expected, Flatten(roundTrip), key + " Record");
    }

    [Test]
    public async Task Should_report_the_native_limit_and_refuse_an_empty_section()
    {
        var native = await ReadNative();
        await Assert.That(native["loft-circle-segment-limit"].Single()).IsEqualTo(0d);
        await Assert.That(LoftSectionMatching.MatchCircular(Sections("leading-circle"), 3).HasValue).IsFalse();
        await Assert.That(native["loft-circle-empty"].Single()).IsEqualTo(-1d);
        await Assert.That(() => LoftSectionMatching.MatchCircular([new(Frame3d.Identity, new([]))], 32)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_build_a_closed_loft_from_rephased_circular_sections()
    {
        const double radius = 4;
        const double height = 6;
        PlanarLoftSection[] input =
        [
            At(0, Arcs(default, radius, 0, [1])),
            In(Turn(.4, height), Arcs(default, radius, -.4, [.25, .25, .25, .25])),
        ];
        var matched = LoftSectionMatching.MatchCircular(input, 4)!.Value;
        var loops = new ImmutableArray<ICurve3d>[matched.Length];
        for (var i = 0; i < matched.Length; i++)
        {
            var plane = input[i].Plane;
            loops[i] = [.. matched[i].Loop.Segments.Select(segment =>
            {
                var placed = PlanarProfilePlacement.Lift(segment, plane);
                return (ICurve3d)new CircularArc3d((Circle3d)placed.Curve, placed.Interval.Min, placed.Interval.Max);
            })];
        }
        var body = BrepPrimitives.CreateLoftWithSquareEnds(loops, 1, 1);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(Math.PI * radius * radius * height).Within(1e-6);
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.03));
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
    }

    private static PlanarLoftSection[] Sections(string key)
    {
        var rect = Rectangle();
        var square = At(10, rect);
        var one = At(0, Arcs(new(2, -1), 3, .7, [1]));
        var split = At(20, Arcs(new(0, 1), 5, -.8, [.13, .32, .55]));
        var reflected = In(Frame(new(3, -2, 20), new(1, 0, 0), new(0, -1, 0)),
            Arcs(new(.4, -.2), 2.5, .6, [.24, .76], clockwise: true));
        return key switch
        {
            "leading-circle" => [one, square, reflected],
            "reflected-plane" => [square, reflected],
            "non-star-loop" => [At(0, Polygon([new(0, 0), new(6, 0), new(6, 1), new(1, 1), new(1, 4), new(6, 4), new(6, 5), new(0, 5)])), split],
            "bezier-conic-lead" =>
            [
                At(0,
                [
                    new ProfileLine(new(-3, -2), new(3, -2)),
                    new ProfileConic(new(3, -2), new(4, 0), new(3, 2), .75),
                    new ProfileBezier([new(3, 2), new(2, 4), new(-2, 4), new(-3, 2)]),
                    new ProfileLine(new(-3, 2), new(-3, -2)),
                ]),
                split with { Plane = Frame(new(8, 3, 30), new(1, 0, 0), new(0, Math.Cos(.7), Math.Sin(.7))) },
            ],
            "point-provenance" => [At(0, [new ProfileLine(rect[0].Start, rect[0].Start), rect[0], rect[1],
                new ProfileLine(rect[2].Start, rect[2].Start), rect[2], rect[3]]), split],
            "circle-tie" => [one, split, In(Turn(.25, 40), Arcs(new(-1, 2), 6, -.2, [.18, .58, .24], clockwise: true))],
            "one-circle" => [one],
            "overlap" => [At(0, Arcs(default, 4, .8, [.13, .32, .55])),
                In(Turn(-.4, 10), Arcs(new(2, -1), 5, 1.1, [.18, .58, .24]))],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
    }

    private static ImmutableArray<PlanarProfileSegment> Rectangle() =>
        Polygon([new(-4, -2), new(4, -2), new(4, 2), new(-4, 2)]);

    private static ImmutableArray<PlanarProfileSegment> Polygon(Point2d[] points) =>
        [.. points.Select((point, i) => (PlanarProfileSegment)new ProfileLine(point, points[(i + 1) % points.Length]))];

    private static ImmutableArray<PlanarProfileSegment> Arcs(Point2d center, double radius, double start, double[] shares,
        bool clockwise = false)
    {
        var arcs = ImmutableArray.CreateBuilder<PlanarProfileSegment>(shares.Length);
        foreach (var share in shares)
        {
            var sweep = share * (clockwise ? -Math.Tau : Math.Tau);
            arcs.Add(new ProfileArc(center, radius, start, sweep));
            start += sweep;
        }
        return arcs.MoveToImmutable();
    }

    private static PlanarLoftSection At(double z, ImmutableArray<PlanarProfileSegment> segments) =>
        In(Frame3d.Identity.Translate(new(0, 0, z)), segments);

    private static PlanarLoftSection In(Frame3d frame, ImmutableArray<PlanarProfileSegment> segments) =>
        new(frame, new(segments));

    private static Frame3d Turn(double angle, double z)
    {
        var (sin, cos) = Math.SinCos(angle);
        return Frame(new(0, 0, z), new(cos, sin, 0), new(-sin, cos, 0));
    }

    private static Frame3d Frame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var frame) ? frame : throw new ArgumentException("The fixture frame is invalid.");

    internal static double[] Flatten(IEnumerable<MatchedLoftSection> sections, bool sampled = false)
    {
        var shapes = sections.ToArray();
        var values = new List<double> { 1, shapes.Length };
        foreach (var section in shapes)
        {
            values.Add(section.Loop.Segments.Length);
            for (var i = 0; i < section.Loop.Segments.Length; i++)
            {
                var count = section.Loop.Segments.Length;
                if (sampled && i != 0 && i != 1 && i != count / 4 && i != count / 2 && i != 3 * count / 4 && i != count - 1)
                    continue;
                switch (section.Loop.Segments[i])
                {
                    case ProfileLine line:
                        values.AddRange([0, line.Start.X, line.Start.Y, line.End.X, line.End.Y]);
                        break;
                    case ProfileArc arc:
                        values.AddRange([1, arc.Center.X, arc.Center.Y, arc.Radius,
                            Math.Cos(arc.StartAngleRadians), Math.Sin(arc.StartAngleRadians), arc.SweepRadians]);
                        break;
                    case ProfileConic conic:
                        values.AddRange([2, conic.Start.X, conic.Start.Y, conic.Apex.X, conic.Apex.Y, conic.End.X, conic.End.Y, conic.Weight]);
                        break;
                    case ProfileBezier bezier:
                        values.Add(3);
                        foreach (var point in bezier.Controls)
                            values.AddRange([point.X, point.Y]);
                        break;
                    default:
                        throw new InvalidOperationException("Unexpected matched segment type.");
                }
                var sources = section.SourceSegments[i];
                values.Add(sources.Length);
                foreach (var source in sources)
                    values.Add(source);
            }
        }
        return values.ToArray();
    }

    internal static async Task Compare(double[] expected, double[] actual, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-10).Because($"{key}, observation {i}");
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");
}
