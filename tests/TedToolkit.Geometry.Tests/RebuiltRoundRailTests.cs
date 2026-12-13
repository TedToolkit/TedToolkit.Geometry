namespace TedToolkit.Geometry.Tests;

internal sealed class RebuiltRoundRailTests
{
    private const double Tolerance = 2e-6;
    private static readonly RoundSectionChart OpenChart = new(new(-8, -8, 8, 8), SurfaceSeamDirections.None);
    private static readonly PlanarSurface3d Bottom = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly PlanarSurface3d Side = new(default, new(1, 0, 0), new(0, 0, 1));

    [Test]
    public async Task Should_rebuild_synchronized_center_and_rail_curves_through_unsorted_wedge_witnesses()
    {
        var (plan, witnesses) = PlanWedge();
        var created = ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, new(new(Bottom, .4), default), OpenChart,
            new(new(Side, -.4), default), OpenChart, Tolerance, out var rails);
        await Assert.That(created).IsTrue();
        await Assert.That(rails!.Centerline.ControlPoints.Length).IsEqualTo(7);
        await Assert.That(rails.GetCornerParameters()).IsEmpty();
        await Assert.That(rails.Centerline.Evaluate(0).X).IsEqualTo(.25).Within(1e-12);
        await Assert.That(rails.Centerline.Evaluate(1).X).IsEqualTo(1.1).Within(1e-12);
        await Assert.That(rails.Centerline.Evaluate(2).X).IsEqualTo(2.8).Within(1e-12);
        await CompareRails("open-wedge", rails, Bottom, Side);

        var native = (await ReadNative())["flush-wedge"];
        ICurve3d[] curves = [rails.Centerline, rails.FirstRail, rails.SecondRail, rails.FirstParameters, rails.SecondParameters];
        for (var i = 0; i < native.Length; i += 16)
        {
            for (var j = 0; j < curves.Length; j++)
                await Assert.That(curves[j].Evaluate(native[i]).OffsetFrom(Read(native, i + 1 + 3 * j)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_rebuild_the_short_directed_arc_across_the_closed_guide_seam()
    {
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The test cylinder needs an XY frame.");
        var cylinder = new CylinderSurface3d(frame, 3);
        var source = new Circle3d(frame, 3);
        double[] angles = [6.75, 5.7, 6.15];
        RoundRailEnd[] ends = [new(source.Evaluate(angles[0]), false, false), new(source.Evaluate(angles[1]), true, true),
            new(source.Evaluate(angles[2]), false, true)];
        var projected = ExactRoundBuilder.TryPlanRoundRailStations(source, new(0, Math.Tau), true, ends, out var plan);
        await Assert.That(projected).IsTrue();
        await Assert.That(plan!.CrossesSeam).IsTrue();

        var witnesses = angles.Select(angle =>
        {
            var (sine, cosine) = Math.SinCos(angle);
            var center = new Point3d(2.6 * cosine, 2.6 * sine, .4);
            return new RoundSectionWitness(new(center, new(angle % Math.Tau, .4), new(center.X, center.Y)), new(-sine, cosine, 0));
        }).ToArray();
        var created = ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, new(new(cylinder, -.4), default),
            new(new(0, 0, Math.Tau, 3), SurfaceSeamDirections.U), new(new(Bottom, .4), default), OpenChart, Tolerance, out var rails);
        await Assert.That(created).IsTrue();
        await Assert.That(rails!.Centerline.ControlPoints.Length).IsGreaterThan(7);
        await Assert.That(rails.FirstParameters.Evaluate(0).X).IsEqualTo(5.7).Within(1e-12);
        await Assert.That(rails.FirstParameters.Evaluate(2).X).IsEqualTo(6.75).Within(1e-12);
        await CompareRails("curved-seam", rails, cylinder, Bottom);

        var skinned = ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, Tolerance, out var sheet);
        await Assert.That(skinned).IsTrue();
        await Assert.That(sheet!.Edges.Length).IsEqualTo(4);
        var surface = sheet.GetFace(new(0)).NurbsForm;
        for (var i = 0; i <= 16; i++)
        {
            var u = i / 8d;
            await Assert.That(surface.Evaluate(u, 0).OffsetFrom(rails.FirstRail.Evaluate(u)).Length).IsLessThan(1e-11);
            await Assert.That(surface.Evaluate(u, 1).OffsetFrom(rails.SecondRail.Evaluate(u)).Length).IsLessThan(1e-11);
            await Assert.That(surface.Evaluate(u, .5).OffsetFrom(rails.Centerline.Evaluate(u)).Length).IsEqualTo(.4).Within(Tolerance);
        }
    }

    [Test]
    public async Task Should_refuse_parallel_offset_supports_and_honor_cancellation()
    {
        var (plan, witnesses) = PlanWedge();
        var support = new RoundStationSupport(new(Bottom, .4), default);
        var created = ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, support, OpenChart, support, OpenChart, Tolerance, out var rails);
        await Assert.That(created).IsFalse();
        await Assert.That(rails).IsNull();
        var cancellation = new CancellationToken(canceled: true);
        await Assert.That(() => ExactRoundBuilder.TryRebuildRoundRails(plan, witnesses, support, OpenChart, support, OpenChart,
            Tolerance, out _, cancellation)).Throws<OperationCanceledException>();
    }

    private static (RoundRailStationPlan Plan, RoundSectionWitness[] Witnesses) PlanWedge()
    {
        var axis = new Vector3d(1, 0, 0);
        var line = new Line3d(default, axis);
        double[] ends = [2.8, .25, 1.1];
        RoundRailEnd[] projection = [new(new(ends[0], 0, 0), false, true), new(new(ends[1], 0, 0), true, true),
            new(new(ends[2], 0, 0), false, false)];
        if (!ExactRoundBuilder.TryPlanRoundRailStations(line, new(0, 4), false, projection, out var plan))
            throw new InvalidOperationException("The test wedge has no station plan.");
        var witnesses = ends.Select(x => new RoundSectionWitness(new(new(x, .4, .4), new(x + .02, .37), new(x - .02, .42)), axis)).ToArray();
        return (plan, witnesses);
    }

    private static async Task CompareRails(string name, RebuiltRoundRails rails, ISurface3d first, ISurface3d second)
    {
        var native = await ReadNative();
        var values = native[name];
        foreach (var knots in new[] { rails.FirstRail.Knots.ToArray(), rails.SecondRail.Knots.ToArray(),
            rails.FirstParameters.Knots.ToArray(), rails.SecondParameters.Knots.ToArray() })
            await Assert.That(rails.Centerline.Knots.SequenceEqual(knots)).IsTrue();

        for (var i = 0; i < values.Length; i += 9)
        {
            var center = Read(values, i);
            var drop = rails.Centerline.DropPoint(center).Solution;
            await Assert.That(drop.HasValue).IsTrue();
            var t = drop!.Value.Parameters.Min;
            await Assert.That(drop.Value.Distance).IsLessThan(Tolerance);
            await Assert.That(rails.FirstRail.Evaluate(t).OffsetFrom(Read(values, i + 3)).Length).IsLessThan(2 * Tolerance);
            await Assert.That(rails.SecondRail.Evaluate(t).OffsetFrom(Read(values, i + 6)).Length).IsLessThan(2 * Tolerance);
        }

        for (var i = 0; i <= 128; i++)
        {
            var t = double.Lerp(rails.Centerline.DomainStart, rails.Centerline.DomainEnd, i / 128d);
            var center = rails.Centerline.Evaluate(t);
            await CheckRail(first, rails.FirstRail, rails.FirstParameters, t, center);
            await CheckRail(second, rails.SecondRail, rails.SecondParameters, t, center);
        }
    }

    private static async Task CheckRail(ISurface3d support, BSplineCurve rail, BSplineCurve2d parameters, double t, Point3d center)
    {
        var uv = parameters.Evaluate(t);
        var point = rail.Evaluate(t);
        await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(2 * Tolerance);
        await Assert.That(center.OffsetFrom(point).Length).IsEqualTo(.4).Within(2 * Tolerance);
    }

    private static Point3d Read(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("rebuilt_round_rails", "TEDTOOLKIT_REBUILT_ROUND_RAILS_REFERENCE");
}
