using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetPanelDevelopmentTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("cylinder-out")]
    [Arguments("cylinder-in")]
    [Arguments("cone")]
    public async Task Should_match_the_pinned_neutral_panel_and_recover_authored_parameters(string name)
    {
        var expected = (await Native())[$"developed-panel-{name}"];
        var source = name switch
        {
            "cylinder-out" => (SheetPanelSurface)new SheetPanelSurface.Cylinder(5, false),
            "cylinder-in" => new SheetPanelSurface.Cylinder(5, true),
            "cone" => new SheetPanelSurface.Cone(Math.PI / 6, false),
            _ => new SheetPanelSurface.Plane(),
        };
        var region = name == "cone" ? new PlanarProfileRegion(Polygon(new(100, 0), new(200, 1), new(100, 1))) :
            new(Polygon(new(0, 0), new(8, 0), new(8, 1.4), new(0, 1.4)),
                [new([new ProfileArc(new(3, .7), .25, 0, -Math.Tau)])]);
        var encoded = JsonSerializer.Serialize(SheetPanelConverter.ToRecord(source));
        var surface = JsonSerializer.Deserialize<SheetPanelSurfaceRecord>(encoded)
            ?? throw new InvalidOperationException("The panel's chart record did not round trip.");
        var result = SheetDevelopmentOperations.DevelopPanel(surface, 2, PlanarProfileConverter.ToRecord(region));
        var json = JsonSerializer.Serialize(result);
        var portable = JsonSerializer.Deserialize<DevelopedSheetPanelRecord>(json)
            ?? throw new InvalidOperationException("The flat panel record did not round trip.");
        var developed = PlanarProfileConverter.ToKernel(portable.Region);
        var loops = new[] { developed.Outer }.Concat(developed.Holes).ToArray();
        await Assert.That(loops.Length).IsEqualTo((int)expected[7]);
        await Assert.That(portable.SourceSegments.Length).IsEqualTo(loops.Length);

        var chart = new SheetPanelChart(SheetPanelConverter.ToKernel(surface), 2);
        var query = name == "cone" ? new Point2d(120, .7) : new Point2d(4.2, 1.1);
        var flat = chart.FlattenPoint(query);
        var parameters = chart.GetParameters(flat, query.Y);
        var spatial = chart.Evaluate(query, .75);
        await Near(flat, expected[0], expected[1]);
        await Near(parameters, expected[2], expected[3]);
        await Near(parameters, query.X, query.Y);
        await Assert.That(spatial.OffsetFrom(new(expected[4], expected[5], expected[6])).Length).IsLessThan(1e-10);
        var cursor = 8;
        for (var i = 0; i < loops.Length; i++)
        {
            var count = (int)expected[cursor++];
            await Assert.That(loops[i].Segments.Length).IsEqualTo(count);
            await Assert.That(loops[i].IsClosed(1e-10)).IsTrue();
            for (var j = 0; j < count; j++)
            {
                var segment = loops[i].Segments[j];
                var kind = segment switch { ProfileLine => 0, ProfileArc => 1, ProfileConic => 2, ProfileBezier => 3, _ => -1 };
                await Assert.That(kind).IsEqualTo((int)expected[cursor++]);
                await Assert.That(portable.SourceSegments[i][j]).IsEqualTo((int)expected[cursor++]);
                foreach (var fraction in new[] { 0d, .5, 1d })
                    await Near(segment.Evaluate(fraction), expected[cursor++], expected[cursor++]);
            }
        }
        await Assert.That(cursor).IsEqualTo(expected.Length);

        if (name == "cone")
        {
            var spiral = developed.Outer.Segments.TakeWhile(segment => segment is ProfileBezier).ToArray();
            await Assert.That(spiral.Length).IsEqualTo(7);
            for (var i = 0; i < spiral.Length; i++)
                for (var j = 0; j <= 8; j++)
                {
                    var t = (i + j / 8d) / spiral.Length;
                    var exact = chart.FlattenPoint(new(100 + 100 * t, t));
                    await Assert.That(spiral[i].Evaluate(j / 8d).DistanceTo(exact)).IsLessThan(1e-4);
                }
        }
    }

    [Test]
    public async Task Should_refuse_collapsed_or_over_budget_neutral_charts()
    {
        var expected = (await Native())["developed-panel-refusals"];
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        var cone = new SheetPanelSurface.Cone(Math.PI / 6, true);
        var cases = new (Action Run, SheetPanelDevelopmentFailure Reason)[]
        {
            (() => new SheetPanelChart(new SheetPanelSurface.Cylinder(1, true), 2), SheetPanelDevelopmentFailure.CylinderRadius),
            (() => new SheetPanelChart(new SheetPanelSurface.Cone(0, false), 2), SheetPanelDevelopmentFailure.ConeHalfAngle),
            (() => new SheetPanelChart(cone, 2).Develop(new(Polygon(new(1, 0), new(4, 0), new(4, 1), new(1, 1)))),
                SheetPanelDevelopmentFailure.ConeApex),
            (() => new SheetPanelChart(cone, 2).Develop(new(Polygon(new(100, 0), new(200, 1e8), new(100, 1e8)))),
                SheetPanelDevelopmentFailure.ConeSpiral),
        };
        foreach (var (run, reason) in cases)
        {
            var error = await Assert.That(run).Throws<SheetPanelDevelopmentException>();
            await Assert.That(error?.Failure).IsEqualTo(reason);
        }
        await Assert.That(() => new SheetPanelChart(new SheetPanelSurface.Plane(), 0)).Throws<ArgumentOutOfRangeException>();
        var chart = new SheetPanelChart(new SheetPanelSurface.Plane(), 2);
        await Assert.That(() => chart.Develop(new(Polygon(new(0, 0), new(1, 0), new(0, 1))), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_keep_a_cone_branch_and_match_its_flat_direction()
    {
        var chart = new SheetPanelChart(new SheetPanelSurface.Cone(Math.PI / 6, true), 2);
        var uv = new Point2d(80, 5 * Math.Tau + .4);
        var direction = new Vector2d(2, 1);
        var flat = chart.FlattenPoint(uv);
        await Near(chart.GetParameters(flat, uv.Y), uv.X, uv.Y);
        await Assert.That(chart.TryFlattenDirection(uv, direction, out var unit)).IsTrue();
        var step = chart.FlattenPoint(new(uv.X + 2e-7, uv.Y + 1e-7)).OffsetFrom(flat);
        await Assert.That(step.TryUnitize(out var finiteDifference)).IsTrue();
        await Assert.That(unit.Dot(finiteDifference)).IsEqualTo(1d).Within(1e-10);
        await Assert.That(chart.TryFlattenDirection(uv, default, out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_the_sampled_chords_and_provenance_of_a_curved_cone_hole()
    {
        var expected = (await Native())["developed-panel-cone-hole"];
        var arc = new ProfileArc(new(110, .7), .05, 0, -Math.Tau);
        var region = new PlanarProfileRegion(Polygon(new(100, 0), new(130, 0), new(130, 1.4), new(100, 1.4)),
            [new([arc])]);
        var chart = new SheetPanelChart(new SheetPanelSurface.Cone(Math.PI / 6, false), 2);
        var developed = chart.Develop(region);
        var hole = developed.Region.Holes.Single();
        await Assert.That(hole.Segments.Length).IsEqualTo((int)expected[0]);
        await Assert.That(expected[1]).IsEqualTo(1d);
        await Assert.That(developed.SourceSegments[1].All(index => index == 0)).IsTrue();
        await Assert.That(hole.IsClosed(1e-10)).IsTrue();
        for (var i = 2; i < expected.Length;)
        {
            var chord = (ProfileLine)hole.Segments[(int)expected[i++]];
            await Near(chord.Start, expected[i++], expected[i++]);
            await Near(chord.End, expected[i++], expected[i++]);
        }
        var maximum = hole.Segments.Select((chord, i) => chord.Evaluate(.5).DistanceTo(
            chart.FlattenPoint(arc.Evaluate((i + .5) / hole.Segments.Length)))).Max();
        await Assert.That(maximum).IsLessThan(1e-4);
    }

    private static PlanarProfileLoop Polygon(params Point2d[] points) =>
        new([.. points.Select((point, i) => new ProfileLine(point, points[(i + 1) % points.Length]))]);

    private static async Task Near(Point2d point, double x, double y) =>
        await Assert.That(point.DistanceTo(new(x, y))).IsLessThan(1e-10);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
