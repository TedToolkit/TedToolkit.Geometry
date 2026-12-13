// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/offset/tests.rs::a_cup_thickened_past_its_bend_still_builds and the
// neighboring offsets derived from surface/torus.rs and offset/offset_executive/p2.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ClosedToroidalBendCupThickeningTests
{
    /// <summary>Retains a regular bend for either offset sign and bridges an inward collapsed bend.</summary>
    [Test]
    [Arguments(1d, 395d / 3, 10d)]
    [Arguments(2d, 874d / 3, 24d)]
    [Arguments(3d, 483d, 42d)]
    [Arguments(-1d, 323d / 3, 6d)]
    [Arguments(-2d, 586d / 3, 8d)]
    [Arguments(-3d, 778d / 3, 8d)]
    public async Task Should_thicken_a_cup_with_a_regular_or_collapsed_closed_bend(double thickness, double pi, double piSquared)
    {
        var cup = CreateCup();
        var source = BrepConverter.ToRecordWithRadialUses(cup);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var original = JsonSerializer.Serialize(source);
        await Assert.That(cup.IsOrientedSheet).IsTrue();
        await Assert.That(cup.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((cup.Faces.Length, cup.Edges.Length, cup.Vertices.Length)).IsEqualTo((3, 6, 4));

        var output = BrepOperations.ThickenSheet(source, thickness);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        var inset = -thickness;
        var regular = inset < 2;
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
            .IsEqualTo(regular ? (8, 13, 8, 11) : (7, 11, 7, 10));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(pi * Math.PI + piSquared * Math.PI * Math.PI).Within(1e-5);

        var supports = ReadCupSupports(body);
        var walls = supports.OfType<CylinderSurface3d>().Select(wall => wall.Radius).Order().ToArray();
        await Assert.That(walls.Length).IsEqualTo(3);
        await Assert.That(walls[0]).IsEqualTo(1).Within(1e-9);
        await Assert.That(walls[1]).IsEqualTo(Math.Min(6 - inset, 6)).Within(1e-9);
        await Assert.That(walls[2]).IsEqualTo(Math.Max(6 - inset, 6)).Within(1e-9);
        var closureFloor = body.Faces.ToArray().Single(face =>
            face.Loops.Length == 2 && Math.Abs(face.Surface.Evaluate(face.Surface.ActiveSurfaceBounds.Midpoint.X,
                face.Surface.ActiveSurfaceBounds.Midpoint.Y).Z - inset) < 1e-9);
        await Assert.That(closureFloor.Loops.Length).IsEqualTo(2);

        if (regular)
        {
            var movedTube = 2 - inset;
            if (movedTube < 4)
                await CheckRingBends(supports, Math.Min(movedTube, 2), Math.Max(movedTube, 2));
            else
                await CheckBoundedOuterBend(body, movedTube);
            await CheckJoinAngle(body, radius: 4, height: inset, angle: 0);
            await CheckJoinAngle(body, radius: 6 - inset, height: 2, angle: 0);
        }
        else
        {
            await CheckRingBends(supports, 2d);
            await CheckJoinAngle(body, radius: 6 - inset, height: inset, angle: Math.PI / 2);
        }

        if (thickness is not (1 or -3))
            return;
        var direct = cup.ThickenSheet(thickness);
        for (var i = 0; i < cup.Faces.Length; i++)
            await Assert.That(ReferenceEquals(cup.Faces[i].NurbsForm, direct.Faces[i].NurbsForm)).IsTrue();
        for (var i = 0; i < cup.Edges.Length; i++)
        {
            await Assert.That(ReferenceEquals(cup.Edges[i].Curve, direct.Edges[i].Curve)).IsTrue();
            await Assert.That(cup.Edges[i].Interval).IsEqualTo(direct.Edges[i].Interval);
        }
    }

    /// <summary>Builds regular inner and outer skins equally spaced from the source cup for either sign.</summary>
    [Test]
    [Arguments(2d)]
    [Arguments(-2d)]
    public async Task Should_thicken_a_regular_cup_symmetrically(double thickness)
    {
        var record = BrepConverter.ToRecordWithRadialUses(CreateCup());
        var original = JsonSerializer.Serialize(record);
        var output = BrepOperations.ThickenSheet(record, thickness, symmetric: true);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
            .IsEqualTo((8, 13, 8, 11));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(718 * Math.PI / 3 + 16 * Math.PI * Math.PI).Within(1e-5);
        var supports = ReadCupSupports(body);
        await CheckRingBends(supports, 1d, 3d);
        var walls = supports.OfType<CylinderSurface3d>().Select(wall => wall.Radius).Order().ToArray();
        await Assert.That(walls.Length).IsEqualTo(3);
        await Assert.That(walls[0]).IsEqualTo(1d).Within(1e-9);
        await Assert.That(walls[1]).IsEqualTo(5d).Within(1e-9);
        await Assert.That(walls[2]).IsEqualTo(7d).Within(1e-9);
        await CheckJoinAngle(body, radius: 4, height: -1, angle: 0);
        await CheckJoinAngle(body, radius: 4, height: 1, angle: 0);
    }

    /// <summary>Preserves refusals at unresolved inward collapse, closure of the floor hole and symmetric collapse.</summary>
    [Test]
    [Arguments(-1.999999d, false)]
    [Arguments(-2.000001d, false)]
    [Arguments(-5d, false)]
    [Arguments(4d, true)]
    [Arguments(-4d, true)]
    public async Task Should_refuse_cup_thickening_outside_the_closed_bend_bridge(double distance, bool symmetric)
    {
        var cup = CreateCup();
        var record = BrepConverter.ToRecordWithRadialUses(cup);
        var original = JsonSerializer.Serialize(record);
        await Assert.That(() => BrepOperations.ThickenSheet(record, distance, symmetric)).Throws<ArgumentException>();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    /// <summary>Reports both skins, the walls on their two free source rims and the original and displaced edges.</summary>
    [Test]
    [Arguments(-1d)]
    [Arguments(1d)]
    public async Task Should_report_regular_one_sided_cup_thickening_history(double thickness)
    {
        var source = BrepConverter.ToRecordWithRadialUses(CreateCup());
        var original = JsonSerializer.Serialize(source);
        var tracked = BrepOperations.ThickenSheetWithHistory(source, thickness);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var ordinary = BrepOperations.ThickenSheet(source, thickness);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        var body = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        var history = tracked.History;
        history.ValidateCounts(new(8, 13), [new(3, 6)]);
        await Assert.That(history.Faces.All(face => face.Origins.Length == 1)).IsTrue();
        for (var i = 0; i < 3; i++)
        {
            await CheckFace(BrepHistoryFaceOrigin.Face(0, i), BrepHistoryChange.Kept);
            await CheckFace(BrepHistoryFaceOrigin.Offset(0, i), BrepHistoryChange.Generated);
        }
        await CheckFace(BrepHistoryFaceOrigin.Edge(0, 2), BrepHistoryChange.Generated);
        await CheckFace(BrepHistoryFaceOrigin.Edge(0, 5), BrepHistoryChange.Generated);

        await Assert.That(history.Edges.Count(edge => edge.Origins.Length == 1)).IsEqualTo(12);
        var untagged = Enumerable.Range(0, history.Edges.Length).Where(i => history.Edges[i].Origins.IsEmpty).ToArray();
        await Assert.That(untagged.Length).IsEqualTo(1);
        var newSeamId = new BrepEdgeId(untagged.Single());
        await Assert.That(HasEnds(body.GetEdge(newSeamId), (1, 0), (1, -thickness))).IsTrue();
        var seamUses = body.GetRadialEdgeUses(newSeamId).ToArray();
        await Assert.That(seamUses is [var a, var b] && a.Face == b.Face).IsTrue();

        var r = 6 + thickness;
        var z = -thickness;
        await CheckEdge(0, (4, 0), (6, 2), (4, z), (r, 2));
        await CheckEdge(1, (6, 2), (6, 10), (r, 2), (r, 10));
        await CheckEdge(2, (1, 0), (1, 0), (1, z), (1, z));
        await CheckEdge(3, (4, 0), (4, 0), (4, z), (4, z));
        await CheckEdge(4, (6, 2), (6, 2), (r, 2), (r, 2));
        await CheckEdge(5, (6, 10), (6, 10), (r, 10), (r, 10));

        async Task CheckFace(BrepHistoryFaceOrigin origin, BrepHistoryChange change) =>
            await Assert.That(history.Faces.Count(face => face.Change == change &&
                face.Origins is [var item] && item == origin)).IsEqualTo(1);

        async Task CheckEdge(int index, (double R, double Z) first, (double R, double Z) last,
            (double R, double Z) movedFirst, (double R, double Z) movedLast)
        {
            var matches = Enumerable.Range(0, history.Edges.Length).Where(i => history.Edges[i].Origins is
                [BrepHistoryEdgeOrigin.Edge { OperandIndex: 0 } edge] && edge.EdgeIndex == index)
                .Select(i => body.GetEdge(new(i))).ToArray();
            await Assert.That(matches.Length).IsEqualTo(2);
            await Assert.That(matches.Count(edge => HasEnds(edge, first, last))).IsEqualTo(1);
            await Assert.That(matches.Count(edge => HasEnds(edge, movedFirst, movedLast))).IsEqualTo(1);
        }
    }

    /// <summary>Joins the two offset rail origins on the sharp ring when the offset bend disappears.</summary>
    [Test]
    [Arguments(2d)]
    [Arguments(3d)]
    public async Task Should_report_both_rail_origins_when_the_cup_bend_collapses(double width)
    {
        var cup = CreateCup();
        var source = BrepConverter.ToRecordWithRadialUses(cup);
        var original = JsonSerializer.Serialize(source);
        var tracked = BrepOperations.ThickenSheetWithHistory(source, -width);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var ordinary = BrepOperations.ThickenSheet(source, -width);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        var body = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        var history = tracked.History;
        history.ValidateCounts(new(7, 11), [new(3, 6)]);

        await Assert.That(history.Faces.All(face => face.Origins.Length == 1)).IsTrue();
        for (var i = 0; i < 3; i++)
        {
            await CheckFace(BrepHistoryFaceOrigin.Face(0, i), BrepHistoryChange.Kept, 1);
            await CheckFace(BrepHistoryFaceOrigin.Offset(0, i), BrepHistoryChange.Generated, i == 1 ? 0 : 1);
        }
        await CheckFace(BrepHistoryFaceOrigin.Edge(0, 2), BrepHistoryChange.Generated, 1);
        await CheckFace(BrepHistoryFaceOrigin.Edge(0, 5), BrepHistoryChange.Generated, 1);
        await Assert.That(history.Edges.Count(edge => edge.Origins.Length == 1)).IsEqualTo(9);
        var mated = Enumerable.Range(0, history.Edges.Length).Where(i => history.Edges[i].Origins.Length == 2).ToArray();
        await Assert.That(mated.Length).IsEqualTo(1);
        var sharp = mated.Single();
        await Assert.That(history.Edges[sharp].Origins is
            [BrepHistoryEdgeOrigin.Edge { OperandIndex: 0, EdgeIndex: 3 },
                BrepHistoryEdgeOrigin.Edge { OperandIndex: 0, EdgeIndex: 4 }]).IsTrue();
        var sharpStation = (R: 6 - width, Z: width);
        await Assert.That(HasEnds(body.GetEdge(new(sharp)), sharpStation, sharpStation)).IsTrue();
        var untagged = Enumerable.Range(0, history.Edges.Length).Where(i => history.Edges[i].Origins.IsEmpty).ToArray();
        await Assert.That(untagged.Length).IsEqualTo(1);
        var newSeamId = new BrepEdgeId(untagged.Single());
        await Assert.That(HasEnds(body.GetEdge(newSeamId), (1, 0), (1, width))).IsTrue();
        var seamUses = body.GetRadialEdgeUses(newSeamId).ToArray();
        await Assert.That(seamUses is [var a, var b] && a.Face == b.Face).IsTrue();

        var expectedCounts = new[] { 1, 2, 2, 1, 1, 2 };
        for (var i = 0; i < expectedCounts.Length; i++)
        {
            var retained = cup.GetEdge(new(i));
            var originalStart = retained.Curve.Evaluate(retained.Interval.Min);
            var originalEnd = retained.Curve.Evaluate(retained.Interval.Max);
            var equivalents = Enumerable.Range(0, history.Edges.Length)
                .Where(index => history.Edges[index].Origins is
                    [BrepHistoryEdgeOrigin.Edge { OperandIndex: 0 } origin] && origin.EdgeIndex == i)
                .Select(index => body.GetEdge(new(index))).ToArray();
            await Assert.That(equivalents.Length).IsEqualTo(expectedCounts[i]);
            await Assert.That(equivalents.Count(edge => HasEnds(edge, Station(originalStart), Station(originalEnd))))
                .IsEqualTo(1);
        }

        async Task CheckFace(BrepHistoryFaceOrigin origin, BrepHistoryChange change, int count) =>
            await Assert.That(history.Faces.Count(face => face.Change == change &&
                face.Origins is [var item] && item == origin)).IsEqualTo(count);

        static (double R, double Z) Station(Point3d point) => (double.Hypot(point.X, point.Y), point.Z);
    }

    /// <summary>Leaves unresolved collapse, symmetric and non-ring cups on the existing unsupported history path.</summary>
    [Test]
    [Arguments(-2.000001d, false)]
    [Arguments(2d, true)]
    [Arguments(2d, false)]
    public async Task Should_refuse_unproved_cup_thickening_history(double thickness, bool symmetric)
    {
        var source = BrepConverter.ToRecordWithRadialUses(CreateCup());
        await Assert.That(() => BrepOperations.ThickenSheetWithHistory(source, thickness, symmetric))
            .Throws<ArgumentException>();
    }

    private static bool HasEnds(BrepEdge edge, (double R, double Z) start, (double R, double Z) end)
    {
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max);
        return Matches(a, start) && Matches(b, end) || Matches(a, end) && Matches(b, start);

        static bool Matches(Point3d point, (double R, double Z) target) =>
            Math.Abs(double.Hypot(point.X, point.Y) - target.R) < 1e-9 && Math.Abs(point.Z - target.Z) < 1e-9;
    }

    private static ISurface3d[] ReadCupSupports(Brep body) => body.Faces.ToArray().Select(face =>
        face.Surface.TryRecognizeAnalyticSupport(0, out var known) && known.IsCertified ? known.Support : null)
        .OfType<ISurface3d>().ToArray();

    private static async Task CheckRingBends(ISurface3d[] supports, params double[] radii)
    {
        var bends = supports.OfType<TorusSurface3d>().OrderBy(bend => bend.MinorRadius).ToArray();
        await Assert.That(bends.Length).IsEqualTo(radii.Length);
        for (var i = 0; i < radii.Length; i++)
        {
            await Assert.That(bends[i].MinorRadius).IsEqualTo(radii[i]).Within(1e-9);
            await Assert.That(bends[i].MajorRadius).IsEqualTo(4d).Within(1e-9);
        }
    }

    private static async Task CheckBoundedOuterBend(Brep body, double tube)
    {
        var surfaces = body.Faces.ToArray().Select(face => face.Surface)
            .Where(surface => surface is { DegreeU: 2, DegreeV: 2 }).ToArray();
        await Assert.That(surfaces.Length).IsEqualTo(2);
        var moved = surfaces.Single(surface =>
        {
            var uv = surface.ActiveSurfaceBounds.Midpoint;
            return Math.Abs(ReadTubeDistance(surface.Evaluate(uv.X, uv.Y)) - tube) < 1e-9;
        });
        var bounds = moved.ActiveSurfaceBounds;
        foreach (var fraction in new[] { 0, .25, .5, .75, 1 })
        {
            var point = moved.Evaluate(bounds.U.Evaluate(.125), bounds.V.Evaluate(fraction));
            await Assert.That(ReadTubeDistance(point)).IsEqualTo(tube).Within(1e-9);
            await Assert.That(double.Hypot(point.X, point.Y) >= 4 - 1e-9 && point.Z <= 2 + 1e-9).IsTrue();
        }

        static double ReadTubeDistance(Point3d point) => double.Hypot(double.Hypot(point.X, point.Y) - 4, point.Z - 2);
    }

    private static async Task CheckJoinAngle(Brep body, double radius, double height, double angle)
    {
        var matches = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex)
                return false;
            var centerline = edge.Curve.Evaluate(edge.Interval.Midpoint);
            return Math.Abs(double.Hypot(centerline.X, centerline.Y) - radius) < 1e-9 &&
                Math.Abs(centerline.Z - height) < 1e-9;
        }).ToArray();
        await Assert.That(matches.Length).IsEqualTo(1);
        var normalAngle = body.GetEdgeSeamNormalAngle(matches.Single());
        await Assert.That(normalAngle.GetValueOrDefault(double.NaN)).IsEqualTo(angle).Within(1e-6);
    }

    private static Brep CreateCup()
    {
        if (!Frame3d.TryCreateFromStep(new(4, 0, 2), new(0, -1, 0), new(0, 0, -1), out var bendFrame))
            throw new InvalidOperationException("The cup bend frame could not be constructed.");
        BSplineCurve[] section =
        [
            new LineSegment3d(new(1, 0, 0), new(4, 0, 0)).ToBSplineCurve(),
            new CircularArc3d(new(bendFrame, 2), 0, Math.PI / 2).ToBSplineCurve(),
            new LineSegment3d(new(6, 0, 2), new(6, 0, 10)).ToBSplineCurve(),
        ];
        return BrepPrimitives.CreateRotationalSweep(section, default, new(0, 0, 1), 360);
    }
}
