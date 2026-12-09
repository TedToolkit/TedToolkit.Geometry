// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/offset/tests.rs::a_slot_shelled_open_at_its_round_end_keeps_the_round_up_to_its_inner_walls.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Opens two adjacent cylindrical sectors and retains the original strips at the continued side walls.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_continue_the_side_walls_into_both_open_round_slot_faces(bool swept)
    {
        var (record, stock, openings) = SplitRoundSlotStock(swept);
        var original = JsonSerializer.Serialize(record);
        var sourceVolume = 10 * (200 + 12.5 * Math.PI);
        var volume = sourceVolume - 8 * (164 + 25 * Math.Asin(.8));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.GetVolume(1e-8)).IsEqualTo(sourceVolume).Within(1e-6);
        await Assert.That(stock.GetFaceEdgeIds(openings[0]).Intersect(stock.GetFaceEdgeIds(openings[1])).Count()).IsEqualTo(1);

        var direct = stock.Shell(-1, openings);
        await CheckSplitRoundSlotResult(direct, volume);
        BrepFaceId[] portableOpenings = swept ? openings : [openings[1], openings[0]];
        var ordinary = swept ? BrepConverter.ToRecordWithRadialUses(direct) : BrepOperations.Shell(record, -1, portableOpenings);
        ordinary.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(ordinary, validateTopology: true);
        if (!swept)
            await CheckSplitRoundSlotResult(body, volume);

        var tracked = BrepOperations.ShellWithHistory(record, -1, portableOpenings);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await CheckSplitRoundSlotHistory(stock, body, openings, tracked.History);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    /// <summary>Keeps the split opening restricted to two connected quarters and a surviving inset.</summary>
    [Test]
    public async Task Should_preserve_split_round_slot_opening_admission_limits()
    {
        var (record, stock, openings) = SplitRoundSlotStock(swept: true);
        var back = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var bounds = GetSplitRoundSlotBoundary(stock, id);
            return NearSplitRoundSlot(bounds.Min.X, 0) && NearSplitRoundSlot(bounds.Max.X, 0);
        });
        await Assert.That(() => stock.Shell(-1, [openings[0]])).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.Shell(record, -1, [openings[0], back])).Throws<NotSupportedException>();
        await Assert.That(() => stock.Shell(-5, openings)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses shell history when a coplanar stock cap lies wholly outside the translated inset footprint.</summary>
    [Test]
    public async Task Should_refuse_split_end_history_for_a_cap_consumed_by_the_back_wall()
    {
        var stock = SweepSplitRoundSlot(20);
        var top = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var bounds = GetSplitRoundSlotBoundary(stock, id);
            return NearSplitRoundSlot(bounds.Min.Z, 10) && NearSplitRoundSlot(bounds.Max.Z, 10);
        });
        var split = stock.SplitFaceByCurves(top, [new LineSegment3d(new(.5, -5, 10), new(.5, 5, 10))], 1e-6);
        if (split is not { } divided)
            throw new InvalidOperationException("The coplanar back strip did not split from the top cap.");
        var rawReport = divided.Body.CheckBrep(BrepValidationLevel.Full);
        var exported = BrepConverter.ToRecordWithRadialUses(divided.Body);
        var splitVertices = exported.Vertices.Select((vertex, index) => (vertex, index)).Where(item =>
            NearSplitRoundSlot(item.vertex.Point.X, .5) && NearSplitRoundSlot(Math.Abs(item.vertex.Point.Y), 5) &&
            NearSplitRoundSlot(item.vertex.Point.Z, 10)).Select(item => item.index).ToArray();
        await Assert.That(splitVertices.Length).IsEqualTo(2);
        await Assert.That(rawReport.Findings.All(finding => finding.Severity == BrepValidationSeverity.Warning ||
            finding.Kind == BrepValidationKind.ToleranceGap && finding.Entity == BrepTopologyEntity.Vertex &&
            splitVertices.Contains(finding.Index))).IsTrue().Because(string.Join(" | ", rawReport.Findings));

        // This public trim cut leaves a roundoff-sized endpoint gap at the two new vertices.
        var source = exported with
        {
            Vertices = [.. exported.Vertices.Select((vertex, i) => splitVertices.Contains(i)
                ? vertex with { Tolerance = Math.Max(vertex.Tolerance, 1e-12) } : vertex)],
        };
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var discarded = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
        {
            var bounds = GetSplitRoundSlotBoundary(body, id);
            return NearSplitRoundSlot(bounds.Min.Z, 10) && NearSplitRoundSlot(bounds.Max.Z, 10) &&
                NearSplitRoundSlot(bounds.Min.X, 0) && NearSplitRoundSlot(bounds.Max.X, .5);
        });
        await Assert.That(discarded.Count()).IsEqualTo(1);
        var openings = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => IsSplitRoundSlotCylinder(ReadSplitRoundSlotTestSupport(body.GetFace(id)))).ToArray();
        await Assert.That(openings.Length).IsEqualTo(2);

        var ordinary = BrepOperations.Shell(source, -1, openings);
        var result = BrepConverter.ToKernel(ordinary, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var volume = 10 * (200 + 12.5 * Math.PI) - 8 * (164 + 25 * Math.Asin(.8));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-6);
        await Assert.That(() => BrepOperations.ShellWithHistory(source, -1, openings)).Throws<NotSupportedException>();
    }

    /// <summary>Rejects a nominally tangent side whose drift over the full wall is larger than the shell tolerance.</summary>
    [Test]
    public async Task Should_refuse_a_long_slot_with_a_tapered_side()
    {
        const double length = 1e6;
        const double drift = 3e-3;
        var stock = SweepSplitRoundSlot(length, drift);
        var ids = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var openings = ids.Where(id => ReadSplitRoundSlotTestSupport(stock.GetFace(id)) is CylinderSurface3d).ToArray();
        var side = ids.Select(id => GetSplitRoundSlotBoundary(stock, id)).Single(bounds =>
            NearSplitRoundSlot(bounds.Min.X, 0) && NearSplitRoundSlot(bounds.Max.X, length) &&
            bounds.Min.Y > 4.99 && NearSplitRoundSlot(bounds.Min.Z, 0) && NearSplitRoundSlot(bounds.Max.Z, 10));
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(openings.Length).IsEqualTo(2);
        await Assert.That(side.Max.Y - side.Min.Y).IsEqualTo(drift).Within(1e-7);
        await Assert.That(() => stock.Shell(-1, openings, 1e-5)).Throws<NotSupportedException>();
    }

    private static async Task CheckSplitRoundSlotHistory(Brep stock, Brep result, BrepFaceId[] openings, BrepHistory history)
    {
        history.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(stock.Faces.Length, stock.Edges.Length)]);
        foreach (var (axis, original, inset) in new[] { (0, 0d, 1d), (1, -5d, -4d), (1, 5d, 4d), (2, 0d, 1d), (2, 10d, 9d) })
        {
            var sources = PlaneFaces(stock, axis, original).OrderBy(id => id.Index);
            var face = PlaneFaces(result, axis, inset).Single();
            var expected = sources.Select(source => BrepHistoryFaceOrigin.Offset(0, source.Index));
            await Assert.That(history.Faces[face.Index].Origins.SequenceEqual(expected)).IsTrue();
            await Assert.That(history.Faces[face.Index].Change).IsEqualTo(BrepHistoryChange.Generated);
        }

        var sourceSeam = stock.GetFaceEdgeIds(openings[0]).Intersect(stock.GetFaceEdgeIds(openings[1])).Single();
        await EdgeOrigin(VerticalEdge(result, 25, 0, 0, 1), sourceSeam);
        await EdgeOrigin(VerticalEdge(result, 25, 0, 9, 10), sourceSeam);
        foreach (var opening in openings)
        {
            var below = GetSplitRoundSlotBoundary(stock, opening).Min.Y < -1;
            var sector = Enumerable.Range(0, result.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
                IsSplitRoundSlotCylinder(ReadSplitRoundSlotTestSupport(result.GetFace(id))) &&
                (GetSplitRoundSlotBoundary(result, id).Min.Y < -1) == below);
            var source = BrepHistoryFaceOrigin.Face(0, opening.Index);
            await Assert.That(history.Faces[sector.Index].Origins.SequenceEqual([source])).IsTrue();
            await Assert.That(history.Faces[sector.Index].Change).IsEqualTo(BrepHistoryChange.Kept);

            var outsideY = below ? -5 : 5;
            await EdgeOrigin(VerticalEdge(result, 20, outsideY, 0, 10), VerticalEdge(stock, 20, outsideY, 0, 10));
            var crossing = VerticalEdge(result, 23, below ? -4 : 4, 1, 9);
            var owners = result.GetRadialEdgeUses(crossing).ToArray().Select(use => use.Face.Index).Distinct().Order();
            await Assert.That(history.Edges[crossing.Index].Faces.SequenceEqual(owners)).IsTrue();
        }

        async Task EdgeOrigin(BrepEdgeId edge, BrepEdgeId source) =>
            await Assert.That(history.Edges[edge.Index].Origins.SequenceEqual(
                [new BrepHistoryEdgeOrigin.Edge(0, source.Index)])).IsTrue();

        static BrepFaceId[] PlaneFaces(Brep body, int axis, double level) => Enumerable.Range(0, body.Faces.Length)
            .Select(i => new BrepFaceId(i)).Where(id => ControlNetOnPlane(body.GetFace(id).Surface, axis, level)).ToArray();

        static bool ControlNetOnPlane(BSplineSurface surface, int axis, double level)
        {
            foreach (var point in surface.ControlPoints)
                if (!NearSplitRoundSlot(axis == 0 ? point.X : axis == 1 ? point.Y : point.Z, level))
                    return false;
            return true;
        }

        static BrepEdgeId VerticalEdge(Brep body, double x, double y, double low, double high) => Enumerable.Range(0, body.Edges.Length)
            .Select(i => new BrepEdgeId(i)).Single(id =>
            {
                var edge = body.GetEdge(id);
                var first = edge.Curve.Evaluate(edge.Interval.Min);
                var last = edge.Curve.Evaluate(edge.Interval.Max);
                return NearSplitRoundSlot(first.X, x) && NearSplitRoundSlot(last.X, x) &&
                    NearSplitRoundSlot(first.Y, y) && NearSplitRoundSlot(last.Y, y) &&
                    NearSplitRoundSlot(Math.Min(first.Z, last.Z), low) && NearSplitRoundSlot(Math.Max(first.Z, last.Z), high);
            });
    }

    private static (BrepRecord Record, Brep Body, BrepFaceId[] Openings) SplitRoundSlotStock(bool swept)
    {
        var pair = Frame3d.Identity.Translate(new(20, 0, 0));
        BrepRecord record;
        if (swept)
            record = BrepConverter.ToRecordWithRadialUses(SweepSplitRoundSlot(20));
        else
        {
            var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -5, 0)), 20, 10, 10);
            var cylinder = BrepPrimitives.CreateCylinder(pair, 5, 10);
            record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(box),
                BrepConverter.ToRecordWithRadialUses(cylinder), BrepBooleanOperation.Union, 1e-5);
        }
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var openings = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
        {
            var bounds = GetSplitRoundSlotBoundary(stock, id);
            return IsSplitRoundSlotCylinder(ReadSplitRoundSlotTestSupport(stock.GetFace(id))) &&
                NearSplitRoundSlot(bounds.Min.X, 20) && NearSplitRoundSlot(bounds.Max.X, 25) &&
                NearSplitRoundSlot(bounds.Min.Z, 0) && NearSplitRoundSlot(bounds.Max.Z, 10);
        }).ToArray();
        if (openings is not [_, _])
            throw new InvalidOperationException("The stock must retain the two separately trimmed opening sectors.");
        return (record, stock, openings);
    }

    private static Brep SweepSplitRoundSlot(double length, double sideDrift = 0)
    {
        var round = new Circle3d(Frame3d.Identity.Translate(new(length, 0, 0)), 5);
        var low = new CircularArc3d(round, -Math.PI / 2, 0).ToBSplineCurve();
        var high = new CircularArc3d(round, 0, Math.PI / 2).ToBSplineCurve();
        var boxEnd = new Point3d(0, 5 - sideDrift, 0);
        return BrepPrimitives.CreateLinearSweep(
            [Line(new(0, -5, 0), new(length, -5, 0)), low, high,
                Line(new(length, 5, 0), boxEnd), Line(boxEnd, new(0, -5, 0))],
            new(0, 0, 1), 10);

        static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    private static async Task CheckSplitRoundSlotResult(Brep body, double expectedVolume)
    {
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6);
        foreach (var y in new[] { -4d, 4d })
        {
            var rails = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
                .Where(id => IsSplitRoundSlotTestRail(body.GetEdge(id), y)).ToArray();
            await Assert.That(rails.Length).IsEqualTo(1);
            var rail = rails.Single();
            var uses = body.GetRadialEdgeUses(rail).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
            var owners = uses.Select(use => ReadSplitRoundSlotTestSupport(body.GetFace(use.Face))).ToArray();
            await Assert.That(owners.Count(IsSplitRoundSlotCylinder)).IsEqualTo(1);
            await Assert.That(owners.OfType<PlanarSurface3d>().Count(plane => NearSplitRoundSlot(plane.Origin.Y, y) &&
                NearSplitRoundSlot(plane.AxisU.Y, 0) && NearSplitRoundSlot(plane.AxisV.Y, 0))).IsEqualTo(1);
            await Assert.That(MeasureSplitRoundSlotRailLifts(body, rail, uses)).IsLessThan(1e-7);
        }
        await CheckOpenShellPoint(body, new(22, -4.5, 5), outside: false);
        await CheckOpenShellPoint(body, new(22, 4.5, 5), outside: false);
        await CheckOpenShellPoint(body, new(22, 3.5, 5), outside: true);
        await CheckOpenShellPoint(body, new(24, 0, 5), outside: true);
    }

    private static ISurface3d? ReadSplitRoundSlotTestSupport(BrepFace face) => face.Plane is { } plane ? plane :
        face.Surface.TryRecognizeAnalyticSupport(0, out var recognition) && recognition.IsCertified ? recognition.Support : null;

    private static bool IsSplitRoundSlotCylinder(ISurface3d? surface) => surface is CylinderSurface3d cylinder &&
        NearSplitRoundSlot(cylinder.Radius, 5) && NearSplitRoundSlot(cylinder.Frame.Origin.X, 20) &&
        NearSplitRoundSlot(cylinder.Frame.Origin.Y, 0) && NearSplitRoundSlot(Math.Abs(cylinder.Frame.ZAxis.Z), 1);

    private static Bounds3d GetSplitRoundSlotBoundary(Brep body, BrepFaceId id)
    {
        var bounds = Bounds3d.Empty;
        foreach (var edgeId in body.GetFaceEdgeIds(id))
        {
            var edge = body.GetEdge(edgeId);
            for (var i = 0; i <= 4; i++)
                bounds = bounds.Include(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d)));
        }
        return bounds;
    }

    private static bool IsSplitRoundSlotTestRail(BrepEdge edge, double y)
    {
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max);
        if (!OnRail(a) || !OnRail(b) || !NearSplitRoundSlot(Math.Min(a.Z, b.Z), 1) ||
            !NearSplitRoundSlot(Math.Max(a.Z, b.Z), 9))
            return false;
        if (edge.Curve is Line3d or LineSegment3d)
            return true;
        if (edge.Curve is not BSplineCurve spline)
            return false;
        var net = spline.Extract(edge.Interval);
        foreach (var weight in net.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        var direction = b.Z > a.Z ? 1 : -1;
        var previous = a.Z;
        foreach (var pole in net.ControlPoints)
        {
            if (!OnRail(pole) || pole.Z < 1 - 1e-7 || pole.Z > 9 + 1e-7 ||
                direction * (pole.Z - previous) < -1e-7)
                return false;
            previous = pole.Z;
        }
        return true;

        bool OnRail(Point3d point) => NearSplitRoundSlot(point.X, 23) && NearSplitRoundSlot(point.Y, y);
    }

    private static double MeasureSplitRoundSlotRailLifts(Brep body, BrepEdgeId id, BrepEdgeUseReference[] uses)
    {
        var edge = body.GetEdge(id);
        var maximum = 0d;
        foreach (var use in uses)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
            for (var i = 0; i <= 4; i++)
            {
                var fraction = i / 4d;
                var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                var lifted = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                maximum = Math.Max(maximum, lifted.OffsetFrom(point).Length);
            }
        }
        return maximum;
    }

    private static bool NearSplitRoundSlot(double actual, double expected) => Math.Abs(actual - expected) <= 1e-7;
}
