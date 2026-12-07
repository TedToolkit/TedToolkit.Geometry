using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetFoldTests
{
    [Test]
    [Arguments("roll")]
    [Arguments("sharp")]
    [Arguments("hem")]
    [Arguments("ring")]
    [Arguments("cone")]
    public async Task Should_match_the_pinned_spatial_frames_and_flat_to_material_queries(string name)
    {
        var expected = (await Native())[$"sheet-fold-{name}"];
        var (sheet, anchors) = name == "cone" ? Cone() : SheetLayoutTests.Create(name);
        var layout = SheetDevelopmentOperations.Develop(sheet, anchors);
        var recorded = JsonSerializer.Deserialize<SheetDevelopmentRecord>(JsonSerializer.Serialize(layout))
            ?? throw new InvalidOperationException("The portable fold input did not round trip.");
        var roots = Enumerable.Range(0, layout.Pieces.Length).Select(index => FrameConverter.ToRecord(Root(index))).ToArray();
        var folded = SheetDevelopmentOperations.Fold(sheet, recorded, roots);
        var actual = Read(folded, recorded);
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(5e-8).Because($"{name} value {i}");

        for (var i = 0; i < layout.Pieces.Length; i++)
            await Assert.That(folded.PanelFrames[layout.Pieces[i][0]]).IsEqualTo(Root(i));
        if (name == "roll")
        {
            foreach (var depth in new[] { 0d, .5, 2d })
            {
                var floor = folded.EvaluatePanelSurface(0, new(50, 40), depth);
                var rollStart = folded.EvaluatePanelSurface(1, new(50, 0), depth);
                var rollEnd = folded.EvaluatePanelSurface(1, new(50, Math.PI / 2), depth);
                var wall = folded.EvaluatePanelSurface(2, new(50, 0), depth);
                await Assert.That(floor.OffsetFrom(rollStart).Length).IsLessThan(1e-9);
                await Assert.That(rollEnd.OffsetFrom(wall).Length).IsLessThan(1e-9);
            }
        }
        if (layout.Bends.Length > 0)
        {
            var zone = layout.Bends.Single();
            var bend = folded.Bends[zone.Joint] ?? throw new InvalidOperationException("The layout's bend did not fold.");
            foreach (var depth in new[] { 0d, .8, 2d })
            {
                var near = new Point2d(zone.Near.Start.X, zone.Near.Start.Y);
                var far = new Point2d(zone.Far.Start.X, zone.Far.Start.Y);
                await Assert.That(bend.Evaluate(near, depth).OffsetFrom(folded.EvaluatePanel(zone.FirstPanel, near, depth)).Length)
                    .IsLessThan(1e-9);
                await Assert.That(bend.Evaluate(far, depth).OffsetFrom(folded.EvaluatePanel(zone.SecondPanel, far, depth)).Length)
                    .IsLessThan(1e-9);
            }
        }
    }

    [Test]
    public async Task Should_require_one_root_per_piece_and_refuse_the_bend_axis_inverse()
    {
        var expected = (await Native())["sheet-fold-roots"];
        await Assert.That(expected[1]).IsEqualTo(1d);
        var (roll, anchors) = SheetLayoutTests.Create("roll");
        var layout = SheetDevelopmentOperations.Develop(roll, anchors);
        await Assert.That(layout.Pieces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(() => SheetDevelopmentOperations.Fold(roll, layout, [])).Throws<ArgumentException>();
        var roots = layout.Pieces.Select((_, i) => FrameConverter.ToRecord(Root(i))).ToArray();
        await Assert.That(() => SheetDevelopmentOperations.Fold(roll, layout with
        {
            Pieces = layout.Pieces.SetItem(0, [0, 0]),
        }, roots)).Throws<ArgumentException>();
        await Assert.That(() => SheetDevelopmentOperations.Fold(roll, layout, roots, new(true)))
            .Throws<OperationCanceledException>();

        var (bracket, bracketAnchors) = SheetLayoutTests.Create("sharp");
        var developed = SheetDevelopmentOperations.Develop(bracket, bracketAnchors);
        var bend = SheetDevelopmentOperations.Fold(bracket, developed, [FrameConverter.ToRecord(Frame3d.Identity)]).Bends.Single()
            ?? throw new InvalidOperationException("The bracket's bend is absent.");
        await Assert.That(bend.TryUnwrap(bend.Axis.Origin, out _)).IsFalse();
    }

    private static List<double> Read(SheetFold folded, SheetDevelopmentRecord development)
    {
        var result = new List<double> { folded.PanelFrames.Length };
        for (var i = 0; i < folded.PanelFrames.Length; i++)
        {
            var frame = folded.PanelFrames[i];
            AddPoint(frame.Origin);
            AddVector(frame.XAxis);
            AddVector(frame.YAxis);
            AddVector(frame.ZAxis);
            var surface = folded.GetPanelSurface(i);
            var query = surface switch
            {
                SheetPanelSurface.Cylinder => new Point2d(35, .55),
                SheetPanelSurface.Cone => new Point2d(104, .6),
                _ => new(2, .5),
            };
            var authored = surface is SheetPanelSurface.Cone ? query with { Y = Math.Tau + query.Y } : query;
            var flat = folded.GetFlatPoint(i, query);
            AddFlat(flat);
            AddFlat(folded.GetPanelParameters(i, flat));
            AddPoint(folded.EvaluatePanel(i, flat, .73));
            AddPoint(folded.EvaluatePanelSurface(i, authored, .73));
            var axis = folded.GetPanelAxis(i);
            result.Add(axis.HasValue ? 1 : 0);
            if (axis is { } rolled)
            {
                AddPoint(rolled.Origin);
                AddVector(rolled.Direction);
            }
        }
        result.Add(folded.Bends.Length);
        for (var i = 0; i < folded.Bends.Length; i++)
        {
            var bend = folded.Bends[i];
            result.Add(bend is null ? 0 : 1);
            if (bend is null)
                continue;
            result.AddRange([bend.AngleRadians, bend.FlatDirection.X, bend.FlatDirection.Y]);
            var axis = bend.Axis;
            AddPoint(axis.Origin);
            AddVector(axis.Direction);
            var point = bend.EvaluateAt(7.5, .37 * bend.AngleRadians, .8);
            AddPoint(point);
            if (!bend.TryUnwrap(point, out var location))
                throw new InvalidOperationException("The sampled bend point has no inverse.");
            AddFlat(location.FlatPoint);
            result.Add(location.Depth);
            AddVector(location.MaterialDirection);
            var parameters = bend.GetParameters(location.FlatPoint);
            result.AddRange([parameters.Along, parameters.AngleRadians]);
            var zone = development.Bends.Single(zone => zone.Joint == i);
            AddPoint(bend.Evaluate(new(zone.Near.Start.X, zone.Near.Start.Y), .8));
            AddPoint(bend.Evaluate(new(zone.Far.Start.X, zone.Far.Start.Y), .8));
        }
        result.Add(folded.LoopMismatches.Length);
        foreach (var mismatch in folded.LoopMismatches)
            result.AddRange([mismatch.Joint, mismatch.Distance, mismatch.AngleRadians]);
        return result;

        void AddFlat(Point2d p) => result.AddRange([p.X, p.Y]);
        void AddPoint(Point3d p) => result.AddRange([p.X, p.Y, p.Z]);
        void AddVector(Vector3d v) => result.AddRange([v.X, v.Y, v.Z]);
    }

    private static (SheetDefinitionRecord Sheet, SheetPanelPlacementRecord[] Anchors) Cone() =>
        (new(2, .3, [new("cone", new SheetPanelSurfaceRecord.Cone(Math.PI / 6, false),
            SheetLayoutTests.Rectangle(100, Math.Tau + .2, 10, .9))]), [new(0, RigidTransform2dRecord.Identity)]);

    private static Frame3d Root(int index) => Frame3d.Identity.Rotate(new(0, 0, 1), .2 + .1 * index)
        .Translate(new(1 + 20d * index, 1 - 3d * index, 2 + 5d * index));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
