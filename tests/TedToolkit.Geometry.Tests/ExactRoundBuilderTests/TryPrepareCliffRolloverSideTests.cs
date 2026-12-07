namespace TedToolkit.Geometry.Tests;

internal sealed class TryPrepareCliffRolloverSideTests
{
    private const double Tolerance = 1e-6;
    private static readonly BrepFaceId Face = new(0);
    private static readonly BrepEdgeId Edge = new(0);

    /// <summary>Compares side extension, the synchronized section cut, and the directed patch rails with the pinned solver.</summary>
    [Test]
    [Arguments("reuse")]
    [Arguments("extend")]
    [Arguments("forward")]
    [Arguments("reverse")]
    [Arguments("two-crossings")]
    [Arguments("existing-split")]
    [Arguments("projected-opposite")]
    [Arguments("missing-contact")]
    public async Task Should_prepare_the_same_side_geometry_as_the_pinned_rollover_solver(string key)
    {
        var observations = await SolidCoreReference.ReadObservations("cliff_rollover_side", "TEDTOOLKIT_CLIFF_ROLLOVER_SIDE_REFERENCE");
        var native = observations[key];
        var original = MakeSide();
        var body = BrepPrimitives.CreateSurfaceSheet(original, tolerance: Tolerance);
        var corner = MakeCorner(key);
        var first = new Point3d(.15, 0, 0);
        var second = new Point3d(.9, 0, 0);
        var extension = key switch
        {
            "reuse" => null,
            "reverse" => new CliffRolloverSideExtension(.5, second, first),
            _ => new CliffRolloverSideExtension(.5, first, second),
        };

        var built = ExactRoundBuilder.TryPrepareCliffRolloverSide(body, Face, Edge,
            out var preparation, extension, corner, Tolerance);

        await Assert.That(built).IsEqualTo(native[0] == 1).Because(key);
        if (!built)
        {
            await Assert.That(preparation).IsNull();
            return;
        }

        var side = preparation!.Surface;
        var bounds = side.GetControlNetBounds();
        await AssertNear(bounds.Min, new(native[1], native[2], 0));
        await AssertNear(bounds.Max, new(native[3], native[4], 0));
        foreach (var point in new Point3d[] { default, new(.5, .75, 0), new(1, 2, 0) })
            await Assert.That(side.TryDropPoint(point, out var drop, distanceTolerance: Tolerance) &&
                drop.Distance <= Tolerance).IsTrue();
        await Assert.That(body.GetFace(Face).NurbsForm.ActiveSurfaceBounds).IsEqualTo(original.ActiveSurfaceBounds);
        var next = 6;
        if (native[5] == 1)
        {
            await Assert.That(preparation.Corner).IsNotNull();
            var cut = preparation.Corner!;
            await AssertNear(cut.Point, ReadPoint(native, next));
            await AssertNear(side.Evaluate(cut.SideParameters.X, cut.SideParameters.Y), cut.Point);
            await AssertNear(corner!.Curve.Evaluate(cut.CornerParameter), cut.Point);
            next += 3;
            await Assert.That(cut.TrimInterval).IsNotNull();
            await Assert.That(cut.TrimInterval!.Value.Min).IsEqualTo(native[next]).Within(Tolerance);
            await Assert.That(cut.TrimInterval.Value.Max).IsEqualTo(native[next + 1]).Within(Tolerance);
            next = await CompareCut(cut.Section.Curve, native, next);
            next = await CompareCut(cut.Section.FirstParameters!, native, next);
            next = await CompareCut(cut.Section.SecondParameters!, native, next);
            if (key == "two-crossings")
                await Assert.That(cut.CornerParameter).IsLessThan(corner.Curve.DomainStart + 1);
        }
        else
            await Assert.That(preparation.Corner).IsNull();

        var split = preparation.Corner?.SplitEdge;
        if (native[next++] == 1)
        {
            await Assert.That(split).IsNotNull();
            var foot = split!.Evaluate(split.DomainStart);
            await Assert.That(foot.Y).IsEqualTo(0).Within(Tolerance);
            await AssertNear(split.Evaluate(split.DomainEnd), preparation.Corner!.Point);
            next = await CompareSamples(split, native, next);
            var rail = preparation.OriginalRail!;
            var end = corner!.RailEnd == CurveEnd.Start ? rail.DomainStart : rail.DomainEnd;
            await AssertNear(rail.Evaluate(end), foot);
        }
        else
            await Assert.That(split).IsNull();
        if (native[next++] == 1)
        {
            await Assert.That(preparation.OriginalRail).IsNotNull();
            next = await CompareSamples(preparation.OriginalRail!, native, next);
        }
        else
            await Assert.That(preparation.OriginalRail).IsNull();
        await Assert.That(next).IsEqualTo(native.Length);
    }

    private static BSplineSurface MakeSide() =>
        new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 2));

    private static CliffRolloverCornerSection? MakeCorner(string key)
    {
        if (key == "extend")
            return null;
        var y = key switch { "reuse" => 1.25, "missing-contact" => 2.75, _ => 2.25 };
        var section = key switch
        {
            "two-crossings" => new BSplineCurve(2, [new(.25, y, 1), new(.45, y, -3), new(.65, y, 1)], [2, 2, 2, 5, 5, 5]),
            "reverse" => new BSplineCurve(1, [new(.25, y, 1), new(.25, y, -1)], [2, 2, 5, 5]),
            _ => new BSplineCurve(1, [new(.25, y, -1), new(.25, y, 1)], [2, 2, 5, 5]),
        };
        var parameter = key switch { "reverse" => 2, "two-crossings" => 4.7, "projected-opposite" => 4.4, _ => 5 };
        var opposite = section.Evaluate(parameter);
        if (key == "projected-opposite")
            opposite = opposite.Along(new(1, 0, 0), .02);
        var first = new BSplineCurve(1, [new(4, -1, 0), new(5, 1, 0)], [2, 2, 5, 5]);
        var second = new BSplineCurve(1, [new(-2, 1, 0), new(-4, 0, 0)], [2, 2, 5, 5]);
        return new(section, opposite, key == "reverse" ? CurveEnd.End : CurveEnd.Start, first, second,
            HasSplitEdge: key == "existing-split");
    }

    private static async Task<int> CompareCut(BSplineCurve curve, double[] native, int index)
    {
        await Assert.That(curve.DomainStart).IsEqualTo(native[index]).Within(Tolerance);
        await Assert.That(curve.DomainEnd).IsEqualTo(native[index + 1]).Within(Tolerance);
        return await CompareSamples(curve, native, index + 2);
    }

    private static async Task<int> CompareSamples(BSplineCurve curve, double[] native, int index)
    {
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        for (var i = 0; i <= 4; i++, index += 3)
            await AssertNear(curve.Evaluate(domain.Evaluate(i / 4d)), ReadPoint(native, index));
        return index;
    }

    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2 * Tolerance).Because($"{actual} vs {expected}");
}
