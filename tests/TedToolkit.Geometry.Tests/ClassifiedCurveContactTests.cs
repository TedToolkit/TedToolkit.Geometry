namespace TedToolkit.Geometry.Tests;

internal sealed class ClassifiedCurveContactTests
{
    /// <summary>Matches the fixed Rust loop assignments and crossing pairs in the source chart.</summary>
    [Test]
    [Arguments("crossing")]
    [Arguments("reverse")]
    [Arguments("tangent")]
    [Arguments("inside")]
    [Arguments("corner")]
    [Arguments("boundary-run")]
    public async Task Should_match_the_native_loop_contacts_and_crossings(string scenario)
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        BrepFaceId face = new(0);
        var curve = scenario switch
        {
            "crossing" => Path(new(0, .5), new(1, .5)),
            "reverse" => Path(new(1, .5), new(0, .5)),
            "tangent" => Path(new(.2, .4), new(.8, .4)),
            "inside" => Path(new(.45, .5), new(.55, .5)),
            "corner" => Path(new(.02, .12), new(.08, .08), new(.14, .04)),
            "boundary-run" => Path(new(.3, .4), new(.42, .4), new(.55, .4), new(.55, .5)),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        var reference = await Reference();
        var loops = body.ClassifyFaceLoopCrossings(face, new(body.GetFace(face).Surface, curve));
        await Assert.That(loops.Length).IsEqualTo(2);
        for (var loop = 0; loop < loops.Length; loop++)
        {
            var expected = reference[$"{scenario}-{loop}"];
            var actual = loops[loop];
            var rawCount = (int)expected[0] / 2;
            var crossingCount = (int)expected[1] / 2;
            await Assert.That(actual.Loop).IsEqualTo(body.GetFace(face).Loops[loop]);
            await Assert.That(actual.Touches.Length).IsEqualTo(rawCount);
            await Assert.That(actual.Crossings.Length).IsEqualTo(crossingCount);
            for (var i = 0; i < rawCount; i++)
            {
                var touch = actual.Touches[i];
                var offset = 2 + 4 * i;
                await Assert.That(touch.Parameter).IsEqualTo(expected[offset]).Within(1e-9);
                // At the C0 departure from the shared run the native raw record uses the
                // new leg toward the hole, while the UV interval still supplies the incoming boundary side.
                var arrival = scenario == "boundary-run" && i == 1
                    ? BrepLoopCurveSide.Boundary : ReadSide(expected[offset + 1], loop);
                await Assert.That(touch.Arrival).IsEqualTo(arrival);
                await Assert.That(touch.Departure).IsEqualTo(ReadSide(expected[offset + 3], loop));
            }
            for (var i = 0; i < crossingCount; i++)
            {
                var crossing = actual.Crossings[i];
                var offset = 2 + 4 * (rawCount + i);
                await Assert.That(crossing.ArrivalParameter).IsEqualTo(expected[offset]).Within(1e-9);
                await Assert.That(crossing.DepartureParameter).IsEqualTo(expected[offset + 2]).Within(1e-9);
                await Assert.That(crossing.EntersLoop).IsEqualTo(ReadSide(expected[offset + 3], loop) == BrepLoopCurveSide.Inside);
            }
        }
    }

    /// <summary>Retains the complete shared boundary interval when it runs through the closed UV curve's origin.</summary>
    [Test]
    public async Task Should_join_a_coincident_run_through_the_closed_curve_origin()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        BrepFaceId face = new(0);
        var curve = Path(new(.5, .4), new(.5, .5), new(.7, .5), new(.7, .3),
            new(.42, .3), new(.42, .4), new(.5, .4));
        var loop = body.ClassifyFaceLoopCrossings(face, new(body.GetFace(face).Surface, curve))[1];
        await Assert.That(loop.Crossings.Length).IsEqualTo(2);
        var entrance = loop.Crossings.ToArray().Single(crossing => crossing.EntersLoop);
        await Assert.That(entrance.ArrivalParameter).IsEqualTo(5d).Within(1e-9);
        await Assert.That(entrance.DepartureParameter).IsEqualTo(0d);
        var exit = loop.Crossings.ToArray().Single(crossing => !crossing.EntersLoop);
        await Assert.That(exit.ArrivalParameter).IsEqualTo(1.4).Within(1e-9);
        await Assert.That(exit.DepartureParameter).IsEqualTo(exit.ArrivalParameter);
    }

    /// <summary>Reports both limits independently when a spline has a positional break.</summary>
    [Test]
    public async Task Should_keep_the_two_curve_limits_at_the_same_parameter()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        BrepFaceId face = new(0);
        var curve = BSplineCurve.FromControlNet(1, [new(.5, .5, 0), new(.42, .5, 0), new(.58, .5, 0),
            new(.5, .5, 0)], [0, 0, 1, 1, 2, 2]);
        var loop = body.ClassifyFaceLoopCrossings(face, new(body.GetFace(face).Surface, curve))[1];
        await Assert.That(loop.Touches.Length).IsEqualTo(2);
        await Assert.That(loop.Touches[0].SurfaceParameters).IsEqualTo(new Point2d(.42, .5));
        await Assert.That(loop.Touches[1].SurfaceParameters).IsEqualTo(new Point2d(.58, .5));
        await Assert.That(loop.Crossings.ToArray()).IsEquivalentTo(new BrepLoopCurveCrossing[] { new(1, 1, false), new(1, 1, true) });
    }

    /// <summary>Restricts contacts to the trace chart and discards a collapsed path on the boundary.</summary>
    [Test]
    public async Task Should_respect_the_trace_chart_and_ignore_a_collapsed_curve()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        BrepFaceId face = new(0);
        var surface = body.GetFace(face).Surface;
        var curve = Path(new(0, .5), new(1, .5));
        var clipped = body.ClassifyFaceLoopCrossings(face, new(surface, curve, new(.2, .1, .8, .9)));
        await Assert.That(clipped[0].Touches.IsEmpty).IsTrue();
        await Assert.That(clipped[1].Crossings.Length).IsEqualTo(2);

        var collapsed = body.ClassifyFaceLoopCrossings(face, new(surface, Path(new(.42, .5), new(.42, .5))));
        await Assert.That(collapsed[1].Touches.IsEmpty).IsTrue();
    }

    /// <summary>Replays the Rust axial and transverse uncertainty decisions, including stationary points.</summary>
    [Test]
    [Arguments("reach-inside", 1.005, .03, .01, false)]
    [Arguments("reach-along", 1.025, .01, 0d, false)]
    [Arguments("reach-across", 1.005, .04, .04, false)]
    [Arguments("reach-stationary-inside", 0d, .006, .006, true)]
    [Arguments("reach-stationary-outside", 0d, .015, 0d, true)]
    public async Task Should_match_the_native_curve_contact_region(string key, double x, double y, double z, bool stationary)
    {
        var reference = await Reference();
        var curve = new LineSegment3d(default, new(stationary ? 0 : 2, 0, 0));
        var result = CurveProximity.MayContainIntersectionContact(curve, .5, new(x, y, z), .01, .05);
        await Assert.That(result).IsEqualTo(reference[key][0] != 0);
    }

    /// <summary>Uses the selected knot side and retains small lateral gaps beside large axial offsets.</summary>
    [Test]
    public async Task Should_measure_the_two_tangents_and_keep_the_perpendicular_component()
    {
        var path = Path(new(0, 0), new(1, 0), new(1, 1));
        var contact = new Point3d(1.005, .03, 0);
        await Assert.That(CurveProximity.MayContainIntersectionContact(path, 1, contact, .01, .05, SplineKnotSide.Left)).IsTrue();
        await Assert.That(CurveProximity.MayContainIntersectionContact(path, 1, contact, .01, .05, SplineKnotSide.Right)).IsFalse();
        var line = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(CurveProximity.MayContainIntersectionContact(line, 0, new(1e8, 1, 0), 1e8, .5)).IsFalse();
        line = new LineSegment3d(new(-1e308, 0, 0), new(-1e308, 1, 0));
        await Assert.That(CurveProximity.MayContainIntersectionContact(line, 0, new(1e308, 0, 0), 1, 1e308)).IsFalse();
    }

    private static BSplineCurve Path(params Point2d[] points)
    {
        var knots = new double[points.Length + 2];
        for (var i = 1; i <= points.Length; i++)
            knots[i] = i - 1;
        knots[^1] = points.Length - 1;
        return new(1, points.Select(p => new Point3d(p.X, p.Y, 0)).ToArray(), knots);
    }

    private static BrepLoopCurveSide ReadSide(double code, int loop) => code switch
    {
        2 => loop == 0 ? BrepLoopCurveSide.Inside : BrepLoopCurveSide.Outside,
        3 => BrepLoopCurveSide.Boundary,
        4 => loop == 0 ? BrepLoopCurveSide.Outside : BrepLoopCurveSide.Inside,
        _ => throw new InvalidDataException($"Unexpected native loop direction {code}."),
    };

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("classified_curve_contacts", "TEDTOOLKIT_CLASSIFIED_CURVE_CONTACTS_REFERENCE");
}
