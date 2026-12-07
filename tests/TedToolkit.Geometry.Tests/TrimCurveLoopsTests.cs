namespace TedToolkit.Geometry.Tests;

internal sealed class TrimCurveLoopsTests
{
    private static readonly (Point2d Start, Point2d End)[] Lines =
    [
        (new(0, 1), new(1, 0)), (new(2, 1), new(1, 0)), (new(2, 1), new(1, 2)), (new(1, 2), new(0, 1)),
        (new(0, 0), new(2, 0)), (new(2, 0), new(4, 0)), (new(4, 0), new(4, 3)),
        (new(4, 3), new(2, 3)), (new(2, 3), new(0, 3)), (new(0, 3), new(0, 0)),
        (new(5, 0), new(6, 0)), (new(6, 0), new(6, 1)), (new(6, 1), new(5, 1)), (new(5, 1), new(5, 0)),
    ];

    [Test]
    [Arguments("ordinary-junction", 5, 6)]
    [Arguments("reversed-junction", 6, 5)]
    [Arguments("wrapped-junction", 4, 9)]
    [Arguments("different-loops", 3, 4)]
    [Arguments("nonadjacent", 4, 7)]
    [Arguments("two-use-junction", 0, 1)]
    public async Task Should_match_the_pinned_junction_order(string name, int first, int second)
    {
        var expected = (await ReadReference())[name];
        var layout = name == "two-use-junction" ? new TrimCurveLoops([new(0, false), new(1, true)], [2]) : Layout();
        var found = layout.TryGetJunction(first, second, out var junction);
        await Assert.That(found).IsEqualTo(expected[0] >= 0);
        if (found)
            await Assert.That(junction).IsEqualTo(new TrimCurveJunction((int)expected[0], (int)expected[1]));
    }

    [Test]
    public async Task Should_append_a_selected_loop_and_insert_a_curve_with_inherited_orientation()
    {
        var source = Layout();
        var result = new TrimCurveLoops([], []).AppendLoop(source, 1).AppendLoop(source, 0).InsertAfter(7, 15);
        await Assert.That(source.GetLoopRange(1)).IsEqualTo(4..10);
        await Assert.That(source.Curves.Length).IsEqualTo(14);
        await CheckLayout(result, (await ReadReference())["append-insert"]);
    }

    [Test]
    [Arguments("uv-corner-touch", 2, 0d, SurfaceParameterAxis.U, 2d)]
    [Arguments("uv-corner-cross", 2, 0d, SurfaceParameterAxis.V, 1d)]
    [Arguments("uv-interior", 5, .5, SurfaceParameterAxis.U, 3d)]
    [Arguments("uv-loop-wrap", 4, 0d, SurfaceParameterAxis.V, .1)]
    [Arguments("uv-near-start", 5, .0005, SurfaceParameterAxis.U, 2d)]
    public async Task Should_distinguish_a_tangent_touch_from_a_crossing_in_uv(string name, int index, double parameter,
        SurfaceParameterAxis axis, double station)
    {
        var expected = (await ReadReference())[name];
        var layout = Layout();
        ICurve2d[] curves = Lines.Select(line => (ICurve2d)new BSplineCurve2d(1, [line.Start, line.End], [0, 0, 1, 1])).ToArray();
        var (first, second) = layout.SampleNearbyPoints(curves, index, parameter);
        await Assert.That(first.OffsetFrom(new(expected[0], expected[1])).Length).IsLessThan(1e-12);
        await Assert.That(second.OffsetFrom(new(expected[3], expected[4])).Length).IsLessThan(1e-12);
        await Assert.That(layout.IsSameSideIntersection(curves, index, parameter, axis, station)).IsEqualTo(expected[6] == 1);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_project_only_samples_on_the_spatial_support(bool offSurface)
    {
        var expected = (await ReadReference())[offSurface ? "spatial-off-surface" : "spatial-touch"];
        var curves = Lines.Select((line, index) => (ICurve3d)SpatialLine(line, offSurface && index == 1 ? 6 : 5)).ToArray();
        var domain = new Bounds2d(0, 0, 6, 3);
        var plane = BSplineSurface.CreateBilinear(new(0, 0, 5), new(6, 0, 5), new(0, 3, 5), new(6, 3, 5))
            .Reparameterize(domain);
        var layout = Layout();
        var (first, second) = layout.SampleNearbyPoints(curves, 2, 0);
        await Assert.That(first.OffsetFrom(new(expected[0], expected[1], expected[2])).Length).IsLessThan(1e-12);
        await Assert.That(second.OffsetFrom(new(expected[3], expected[4], expected[5])).Length).IsLessThan(1e-12);
        await Assert.That(layout.IsSameSideIntersection(curves, 2, 0, SurfaceParameterAxis.U, 2, plane, domain, 1e-6))
            .IsEqualTo(expected[6] == 1);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_contacts_near_the_original_piece_and_move_only_contacts_on_the_additional_piece(bool zeroTangent)
    {
        var expected = (await ReadReference())[zeroTangent ? "contact-zero-tangent" : "contact-linear"];
        var source = zeroTangent
            ? new BSplineCurve(2, [new(0, 0, 0), new(1, 0, 0), new(0, 0, 0)], [0, 0, 0, 1, 1, 1])
            : new BSplineCurve(1, [new(0, 0, 0), new(4, 0, 0)], [0, 0, 1, 1]);
        var (retained, additional) = source.Split(.5);
        double[] parameters = zeroTangent ? [.499, .503, .507, .9, 1.2, .9] : [.499, .501, .506, .9, 1.2, .9];
        var contacts = parameters.Select((value, index) => new TrimCurveContact(index == parameters.Length - 1 ? 2 : 0, value)).ToArray();
        var result = TrimCurveLoops.ReassignSplitContacts(contacts, 0, retained, 1, additional,
            tolerance: zeroTangent ? 1e-6 : .01);
        for (var i = 0; i < result.Length; i++)
        {
            await Assert.That(result[i].CurveIndex).IsEqualTo((int)expected[2 * i]);
            await Assert.That(result[i].Parameter).IsEqualTo(expected[2 * i + 1]);
            await Assert.That(contacts[i].CurveIndex).IsEqualTo(i == parameters.Length - 1 ? 2 : 0);
        }
        await Assert.That(() => TrimCurveLoops.ReassignSplitContacts(contacts, 0, retained, 0, additional))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_split_the_middle_loop_preserving_neighbor_loops_and_cut_parameters()
    {
        var native = await ReadReference();
        var source = Layout();
        var axis = new BSplineCurve(1, [new(2, -1, 0), new(2, 4, 0)], [0, 0, 1, 1]);
        var split = source.SplitAlongIsoCurve(new(4, 5), new(7, 8), axis, new(.2, .8), 15);
        await CheckLayout(split.Loops, native["split-middle"]);
        var cut = native["cut-geometry"];
        await Assert.That(split.Segment.DomainStart).IsEqualTo(cut[0]).Within(1e-12);
        await Assert.That(split.Segment.DomainEnd).IsEqualTo(cut[1]).Within(1e-12);
        await Assert.That(split.ForwardCurveIndex).IsEqualTo(15);
        await Assert.That(split.ReverseCurveIndex).IsEqualTo(16);
        await Assert.That(split.Segment.Evaluate(split.Segment.DomainStart).OffsetFrom(new(cut[2], cut[3], 0)).Length)
            .IsLessThan(1e-12);
        await Assert.That(split.Segment.Evaluate(split.Segment.DomainEnd).OffsetFrom(new(cut[4], cut[5], 0)).Length)
            .IsLessThan(1e-12);
        await Assert.That(source.Curves.Length).IsEqualTo(14);

        var spatial = Lines.Select(line => (ICurve3d)SpatialLine(line, 0)).Append(axis).Append(split.Segment).Append(split.Segment).ToArray();
        for (var loop = 1; loop <= 2; loop++)
        {
            var uses = split.Loops.Curves[split.Loops.GetLoopRange(loop)].ToArray();
            var area = 0d;
            for (var i = 0; i < uses.Length; i++)
            {
                var from = Endpoint(uses[i], start: true);
                var to = Endpoint(uses[i], start: false);
                await Assert.That(to.OffsetFrom(Endpoint(uses[(i + 1) % uses.Length], start: true)).Length).IsLessThan(1e-12);
                area += from.X * to.Y - from.Y * to.X;
            }
            await Assert.That(area / 2).IsEqualTo(6).Within(1e-12);
        }

        await Assert.That(() => source.SplitAlongIsoCurve(new(4, 5), new(10, 11), axis, new(.2, .8), 15)).Throws<ArgumentException>();
        await Assert.That(() => source.SplitAlongIsoCurve(new(4, 5), new(7, 8), axis, new(.2, .8), 13)).Throws<ArgumentOutOfRangeException>();

        Point3d Endpoint(OrientedCurveIndex use, bool start)
        {
            var curve = spatial[use.CurveIndex];
            return curve.Evaluate(start != use.Reversed ? curve.DomainStart : curve.DomainEnd);
        }
    }

    private static async Task CheckLayout(TrimCurveLoops layout, double[] expected)
    {
        var count = (int)expected[0];
        await Assert.That(layout.LoopCounts.Length).IsEqualTo(count);
        await Assert.That(layout.LoopCounts.ToArray().SequenceEqual(expected.Skip(1).Take(count).Select(value => (int)value))).IsTrue();
        await Assert.That(layout.Curves.Length).IsEqualTo((expected.Length - count - 1) / 2);
        for (var i = 0; i < layout.Curves.Length; i++)
        {
            var offset = count + 1 + i * 2;
            await Assert.That(layout.Curves[i]).IsEqualTo(new OrientedCurveIndex((int)expected[offset], expected[offset + 1] == 1));
        }
    }

    private static TrimCurveLoops Layout() => new(Enumerable.Range(0, Lines.Length)
        .Select(index => new OrientedCurveIndex(index, index == 1)).ToArray(), [4, 6, 4]);

    private static LineSegment3d SpatialLine((Point2d Start, Point2d End) line, double z) =>
        new(new(line.Start.X, line.Start.Y, z), new(line.End.X, line.End.Y, z));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("trim_curve_loops", "TEDTOOLKIT_TRIM_CURVE_LOOPS_REFERENCE");
}
