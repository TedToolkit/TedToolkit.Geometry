namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class EndpointContactTests
{
    /// <summary>Checks paired tolerance ranges at clipped query endpoints and an isolated interior tangent.</summary>
    [Test]
    public async Task Should_match_native_endpoint_witnesses_in_both_operand_orders()
    {
        var observations = await SolidCoreReference.ReadObservations("endpoint_contacts", "TEDTOOLKIT_ENDPOINT_CONTACTS_REFERENCE");
        var line = Polyline(default, new(1, 0, 0));
        var parabola = new BSplineCurve(2, [new(0, .0625, 0), new(.5, -.1875, 0), new(1, .5625, 0)], [0, 0, 0, 1, 1, 1]);
        var clipped = new ParameterInterval(.22, .9);
        var direct = line.IntersectCurve(parabola, .001, clipped);
        var swapped = parabola.IntersectCurve(line, .001, otherInterval: clipped);
        var far = line.IntersectCurve(parabola, .001, new(.15, .9));
        foreach (var (name, result, first, second) in new[]
        {
            ("first-endpoint", direct, line, parabola), ("second-endpoint", swapped, parabola, line),
        })
        {
            var expected = observations[name];
            await Assert.That(expected[1]).IsEqualTo(0).Because(name);
            await Assert.That(result.Points.Length).IsEqualTo(0).Because(name);
            await Assert.That(result.LinearOverlaps.Length).IsEqualTo(0).Because(name);
            await Assert.That(result.CurvedOverlaps.Length).IsEqualTo(1).Because(name);
            var range = result.CurvedOverlaps.Single();
            await Assert.That(range.FirstParameters.Min).IsEqualTo(expected[2]).Within(2e-6).Because(name);
            await Assert.That(range.SecondStartParameter).IsEqualTo(expected[3]).Within(2e-6).Because(name);
            await Assert.That(range.FirstParameters.Max).IsEqualTo(expected[5]).Within(2e-6).Because(name);
            await Assert.That(range.SecondEndParameter).IsEqualTo(expected[6]).Within(2e-6).Because(name);
            var firstGap = first.Evaluate(range.FirstParameters.Min).OffsetFrom(second.Evaluate(range.SecondStartParameter)).Length;
            var lastGap = first.Evaluate(range.FirstParameters.Max).OffsetFrom(second.Evaluate(range.SecondEndParameter)).Length;
            await Assert.That(firstGap).IsEqualTo(expected[4]).Within(2e-8).Because(name);
            await Assert.That(lastGap).IsEqualTo(expected[7]).Within(2e-8).Because(name);
            await Assert.That(Math.Max(firstGap, lastGap)).IsLessThanOrEqualTo(range.Distance);
        }
        var separate = observations["endpoint-outside-tolerance"];
        await Assert.That(far.CurvedOverlaps.Length).IsEqualTo(0);
        var isolated = far.Points.Single();
        await Assert.That(isolated.FirstParameter).IsEqualTo(separate[2]).Within(2e-6);
        await Assert.That(isolated.SecondParameter).IsEqualTo(separate[3]).Within(2e-6);
        await Assert.That(isolated.Contact.Kind).IsEqualTo(CurveIntersectionContactKind.Tangent);
    }

    /// <summary>Replays the native range guard and duplicate chain at the contact refinement phase.</summary>
    [Test]
    public async Task Should_keep_a_contact_beside_a_range_and_merge_point_contacts_on_one_certified_path()
    {
        var first = Polyline(default, new(1, 0, 0), new(2, 0, 0));
        var second = Polyline(default, new(1, 0, 0), new(2, 1, 0));
        var unit = new ParameterInterval(0, 1);
        const double tolerance = 1e-3;
        var contact = ReadPoint(first, second, .5, tolerance);
        var range = new SplineCurveOverlap(new(0, .48), 0, .48, 0);
        var guarded = first.MoveContactsToCurveEnds(second, unit, unit, [contact], [range], tolerance);
        await Assert.That(guarded.Single()).IsEqualTo(contact);

        var otherAxisOnly = new SplineCurveOverlap(new(.9, .95), .2, .25, 0);
        await Assert.That(first.MoveContactsToCurveEnds(second, unit, unit, [contact], [otherAxisOnly], tolerance).Single())
            .IsEqualTo(contact);

        var touching = new SplineCurveOverlap(new(.5, .52), .5, .52, 0);
        var moved = first.MoveContactsToCurveEnds(second, unit, unit, [contact], [touching], tolerance).Single();
        await Assert.That(moved.FirstParameter).IsEqualTo(0);
        await Assert.That(moved.SecondParameter).IsEqualTo(0);

        var chain = new[] { ReadPoint(first, second, .1, tolerance), ReadPoint(first, second, .3, tolerance), contact };
        var kept = first.MoveContactsToCurveEnds(second, unit, unit, chain, [], tolerance).Single();
        await Assert.That(kept.FirstParameter).IsEqualTo(0);
        await Assert.That(kept.SecondParameter).IsEqualTo(0);
        await Assert.That(kept.Distance).IsEqualTo(0);
    }

    /// <summary>Checks the whole paired stretch when both of its ends meet but its interior departs.</summary>
    [Test]
    public async Task Should_keep_a_contact_when_the_stretch_to_another_endpoint_leaves_tolerance()
    {
        var first = Polyline(default, new(.5, 0, 0), new(1, 0, 0));
        var second = Polyline(default, new(.5, .1, 0), new(1, 0, 0));
        var unit = new ParameterInterval(0, 1);
        var hit = ReadPoint(first, second, 1, .001);
        var result = first.MoveContactsToCurveEnds(second, unit, unit, [hit], [], .001);
        await Assert.That(result.Single()).IsEqualTo(hit);
    }

    /// <summary>Checks that a true interior crossing keeps its witness even inside a narrow tolerance band.</summary>
    [Test]
    public async Task Should_keep_a_transverse_crossing_near_an_in_tolerance_endpoint()
    {
        var first = Polyline(default, new(1, 0, 0));
        var second = Polyline(new(0, -.0005, 0), new(1, .0005, 0));
        var unit = new ParameterInterval(0, 1);
        var hit = ReadPoint(first, second, .5, .001);
        await Assert.That(hit.Contact.Kind).IsEqualTo(CurveIntersectionContactKind.Crossing);
        await Assert.That(first.CanCertifyPairedPath((0, .5), second, (0, .5), .001)).IsTrue();
        await Assert.That(first.MoveContactsToCurveEnds(second, unit, unit, [hit], [], .001).Single()).IsEqualTo(hit);
    }

    private static BSplineCurve Polyline(params Point3d[] points) => new(1, points,
        points.Length == 2 ? [0, 0, 1, 1] : [0, 0, .5, 1, 1]);

    private static SplineCurveIntersection ReadPoint(BSplineCurve first, BSplineCurve second, double parameter, double tolerance)
    {
        var side = parameter == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
        var a = first.EvaluateJet(parameter, side);
        var b = second.EvaluateJet(parameter, side);
        if (!CurveIntersectionContact.TryClassify(a, b, tolerance, out var contact))
            throw new InvalidOperationException("The regression fixture does not contain a classifiable contact.");
        return new(parameter, parameter, side, side, a.Position, b.Position, a.Position.OffsetFrom(b.Position).Length, contact);
    }
}
