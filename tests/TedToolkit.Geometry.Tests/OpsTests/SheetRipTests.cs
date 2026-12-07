using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetRipTests
{
    private static readonly SheetPanelPlacementRecord[] Anchor = [new(0, RigidTransform2dRecord.Identity)];

    [Test]
    [Arguments("straight")]
    [Arguments("notch-middle")]
    [Arguments("notch-side")]
    [Arguments("arc-sampled")]
    [Arguments("arc-exact")]
    [Arguments("roll")]
    [Arguments("self-tube")]
    [Arguments("cone")]
    [Arguments("varying")]
    public async Task Should_match_pinned_ripped_outlines_provenance_and_pieces(string name)
    {
        var sheet = SheetReliefTests.RoundTrip(Create(name));
        var flat = SheetReliefTests.RoundTrip(SheetDevelopmentOperations.Develop(sheet, Anchor));
        var roots = Enumerable.Range(0, flat.Pieces.Length)
            .Select(i => FrameConverter.ToRecord(Frame3d.Identity.Translate(new(10 * i, 2 * i, 3 * i)))).ToArray();
        var folded = SheetDevelopmentOperations.Fold(sheet, flat, roots);
        var actual = new List<double> { flat.Pieces.Length, flat.Bends.Length, flat.Trims.Length, flat.LoopMismatches.Length,
            folded.LoopMismatches.Length, folded.Bends.Count(bend => bend is not null) };
        var areaFields = new HashSet<int>();
        foreach (var piece in flat.Pieces)
        {
            actual.Add(piece.Length);
            actual.AddRange(piece.Select(panel => (double)panel));
        }
        for (var i = 0; i < flat.Panels.Length; i++)
        {
            var shift = flat.Placements[i].Translation;
            var origin = folded.PanelFrames[i].Origin;
            actual.AddRange([shift.X, shift.Y, origin.X, origin.Y, origin.Z]);
            var panel = flat.Panels[i] ?? throw new InvalidOperationException("The ripped panel is missing.");
            var region = PlanarProfileConverter.ToKernel(panel.Region);
            await Assert.That(region.Outer.IsClosed(1e-6)).IsTrue();
            areaFields.Add(actual.Count);
            SheetReliefTests.AppendRegion(actual, region);
            for (var edge = 0; edge < panel.SourceSegments[0].Length; edge++)
                actual.AddRange([panel.SourceSegments[0][edge], panel.RipJoints.IsEmpty ? -1 : panel.RipJoints[0][edge] ?? -1]);
        }
        await CompareToNative(name, actual, 2e-7, areaFields);

        var first = SheetPanelConverter.ToKernel(flat.Panels[0]!);
        var ripEdges = first.Region.Outer.Segments.Where((_, i) => first.RipJoints[0][i] == 0).ToArray();
        if (name.StartsWith("notch", StringComparison.Ordinal))
        {
            await Assert.That(first.Region.GetSignedArea().Value).IsEqualTo(5760).Within(1e-9);
            await Assert.That(ripEdges.Length).IsEqualTo(2);
            await Assert.That(ripEdges.Sum(seg => seg.Start.DistanceTo(seg.End))).IsEqualTo(80).Within(1e-9);
        }
        if (name == "arc-exact")
        {
            var arc = ripEdges.OfType<ProfileArc>().Single();
            await Assert.That(arc.Radius).IsEqualTo(24.5);
            await Assert.That(ripEdges.OfType<ProfileLine>().Count()).IsEqualTo(2);
        }
        if (name == "arc-sampled")
        {
            var cubics = ripEdges.OfType<ProfileBezier>().ToArray();
            await Assert.That(cubics.Length).IsEqualTo(32);
            foreach (var cubic in cubics)
                for (var sample = 0; sample <= 8; sample++)
                    await Assert.That(cubic.Evaluate(sample / 8d).DistanceTo(new(0, 23))).IsEqualTo(24.5).Within(1e-3);
        }
        if (name == "roll")
            await Assert.That(ripEdges.Single().Start.Y).IsEqualTo((Math.PI / 2 - 2d / 30) * 29).Within(1e-9);
        if (name == "self-tube")
        {
            await Assert.That(flat.Pieces.Length).IsEqualTo(1);
            await Assert.That(ripEdges.Length).IsEqualTo(2);
            await Assert.That(ripEdges.Min(e => e.Start.Y)).IsEqualTo(.6 * 29 / 30).Within(1e-9);
            await Assert.That(ripEdges.Max(e => e.Start.Y)).IsEqualTo((Math.Tau - .9 / 30) * 29).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_match_pinned_rip_refusals_and_preserve_joint_indices()
    {
        var sheet = Bracket();
        var joint = sheet.Joints[0];
        var rip = (SheetConnectionRecord.Rip)joint.Connection;
        (SheetConnectionRecord.Rip Rip, SheetRipFailure Reason)[] cases =
        [
            (rip with { TurnsRadians = [0] }, SheetRipFailure.SampleCount),
            (rip with { FirstCurves = [new ProfileBezierRecord([new(0, 0), new(double.NaN, 0), new(70, 0), new(100, 0)])] },
                SheetRipFailure.NonfiniteGeometry),
            (rip with { Lap = new SheetRipLapRecord.Fixed(-1, .25) }, SheetRipFailure.InvalidLap),
            (rip with { FirstEdge = [default, default] }, SheetRipFailure.OffSurface),
            (rip with { FirstEdge = [new(0, 5), new(100, 5)] }, SheetRipFailure.OffOutline),
            (rip with { FirstEdge = [.. rip.FirstEdge.Reverse()] }, SheetRipFailure.AgainstOutline),
        ];
        var actual = new List<double>();
        foreach (var (invalid, reason) in cases)
        {
            var input = sheet with { Joints = [joint with { Connection = invalid }] };
            var reported = await Assert.That(() => SheetDevelopmentOperations.Develop(input, Anchor)).Throws<SheetRipException>();
            actual.Add(reported?.Joint == 0 && reported.Failure == reason ? 1 : 0);
        }
        await CompareToNative("refusals", actual, 0);
    }

    private static SheetDefinitionRecord Create(string name)
    {
        if (name is "arc-sampled" or "arc-exact")
            return HalfRound(name == "arc-exact");
        if (name == "roll")
        {
            var a = new SheetJointAnchorRecord(0, new(100, Math.PI / 2), new(-1, 0));
            var b = new SheetJointAnchorRecord(1, new(100, 0), new(-1, 0));
            return new(2, .3, [Roll(30, 100, Math.PI / 2), Plane("wall", 100, 30)],
                [LineJoint(a, b, 100, 0, new SheetRipLapRecord.Fixed(2, 0))]);
        }
        if (name == "self-tube")
        {
            var a = new SheetJointAnchorRecord(0, default, new(1, 0));
            var b = new SheetJointAnchorRecord(0, new(0, Math.Tau), new(1, 0));
            return new(2, .3, [Roll(30, 100, Math.Tau)], [LineJoint(a, b, 100, 0, new SheetRipLapRecord.Fixed(.6, .9))]);
        }
        if (name == "cone")
        {
            var cone = new SheetPanelRecord("cone", new SheetPanelSurfaceRecord.Cone(Math.PI / 6, false),
                SheetLayoutTests.Rectangle(40, .2, 50, .7));
            var points = Enumerable.Range(0, 17).Select(i => 50 * i / 16d).ToArray();
            var rip = new SheetConnectionRecord.Rip([.. points.Select(x => new Coordinate2(40 + x, .2))],
                [.. points.Select(x => new Coordinate2(x, 0))], [.. new double[17]], new SheetRipLapRecord.Fixed(5, 0));
            return new(2, .3, [cone, Plane("unused", 50, 30)],
                [new(new(0, new(40, .2), new(1, 0)), new(1, default, new(1, 0)), rip)]);
        }
        var sheet = Bracket();
        if (name == "varying")
        {
            var joint = sheet.Joints[0];
            var rip = new SheetConnectionRecord.Rip(Along(joint.First), Along(joint.Second),
                [0, Math.PI / 6, Math.PI / 2, Math.PI / 6, 0], new SheetRipLapRecord.Miter(.2));
            return sheet with { Joints = [joint with { Connection = rip }] };
        }
        if (name is "notch-middle" or "notch-side")
        {
            var x = name == "notch-middle" ? 40d : 10;
            var panel = sheet.Panels[0] with
            {
                Region = Polygon([new(0, 0), new(x, 0), new(x, 10), new(x + 20, 10), new(x + 20, 0),
                    new(100, 0), new(100, 60), new(0, 60)]),
            };
            return sheet with { Panels = sheet.Panels.SetItem(0, panel) };
        }
        return sheet;

        static ImmutableArray<Coordinate2> Along(SheetJointAnchorRecord a) =>
            [.. Enumerable.Range(0, 5).Select(i => Offset(a, i * 25))];
    }

    private static SheetDefinitionRecord Bracket()
    {
        var chart = RigidTransform2d.Create(1.1, new(7, -3));
        var region = chart.Transform(PlanarProfileConverter.ToKernel(SheetLayoutTests.Rectangle(0, -20, 100, 20)));
        var a = new SheetJointAnchorRecord(0, default, new(1, 0));
        var b = new SheetJointAnchorRecord(1, new(7, -3), new(chart.Cosine, chart.Sine));
        return new(2, .5, [Plane("base", 100, 60), new("flange", new SheetPanelSurfaceRecord.Plane(), PlanarProfileConverter.ToRecord(region))],
            [LineJoint(a, b, 100, Math.PI / 2, new SheetRipLapRecord.Fixed(.5, .25))]);
    }

    private static SheetDefinitionRecord HalfRound(bool exact)
    {
        const double radius = 27.5;
        var plate = Polygon([new(-radius, 23), new(-radius, -23), new(radius, -23), new(radius, 23)]);
        var arc = new ProfileArcRecord(new(0, 23), radius, 0, Math.PI);
        var curved = plate with { Outer = new(plate.Outer.Segments.SetItem(3, arc)) };
        var samples = Enumerable.Range(0, 33).Select(i => i * Math.PI / 32).ToArray();
        var rip = new SheetConnectionRecord.Rip([.. samples.Select(angle => new Coordinate2(radius * Math.Cos(angle), 23 + radius * Math.Sin(angle)))],
            [.. samples.Select(angle => new Coordinate2(0, angle))], [.. samples.Select(_ => -Math.PI / 2)], new SheetRipLapRecord.Fixed(3, 0))
        {
            FirstCurves = exact ? [arc] : [],
        };
        return new(2, .3, [new("plate", new SheetPanelSurfaceRecord.Plane(), curved), Roll(radius, 36, Math.PI)],
            [new(new(0, new(radius, 23), new(-1, 0)), new(1, default, new(0, 1)), rip)]);
    }

    private static SheetJointRecord LineJoint(SheetJointAnchorRecord a, SheetJointAnchorRecord b, double length, double turn, SheetRipLapRecord lap) =>
        new(a, b, new SheetConnectionRecord.Rip([a.Origin, Offset(a, length)], [b.Origin, Offset(b, length)], [turn, turn], lap));

    private static Coordinate2 Offset(SheetJointAnchorRecord a, double distance) =>
        new(a.Origin.X + distance * a.Direction.X, a.Origin.Y + distance * a.Direction.Y);

    private static SheetPanelRecord Roll(double radius, double length, double angle) =>
        new("roll", new SheetPanelSurfaceRecord.Cylinder(radius, true), SheetLayoutTests.Rectangle(0, 0, length, angle));

    private static SheetPanelRecord Plane(string name, double width, double height) =>
        new(name, new SheetPanelSurfaceRecord.Plane(), SheetLayoutTests.Rectangle(0, 0, width, height));

    private static PlanarProfileRegionRecord Polygon(Coordinate2[] points) =>
        new(new([.. points.Select((p, i) => new ProfileLineRecord(p, points[(i + 1) % points.Length]))]), []);

    private static async Task CompareToNative(string name, List<double> actual, double tolerance, HashSet<int>? areaFields = null)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))[$"sheet-rip-{name}"];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
        {
            var limit = areaFields?.Contains(i) == true ? Math.Max(tolerance, 1e-9 * Math.Abs(expected[i])) : tolerance;
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(limit).Because($"{name} value {i}");
        }
    }
}
