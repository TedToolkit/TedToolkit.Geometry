// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/offset/tests.rs::a_box_with_a_rounded_top_edge_open_at_its_top_keeps_its_bridged_rim.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class ShellTests
{
    /// <summary>Ends the surviving inset round on a planar bridge and preserves the open rim in both placements.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_bridge_an_isolated_convex_round_below_the_open_top(bool placed)
    {
        var (source, sourceOpening) = CreateRoundedTopOpeningStock();
        var frame = Frame3d.Identity;
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        if (placed)
        {
            await Assert.That(Frame3d.TryCreateOrthonormal(new(40, -20, 11), new(1, 2, 0), new(0, 0, 1), out frame)).IsTrue();
            stock = stock.Transform(Transform3d.FromFrame(frame));
            source = BrepConverter.ToRecordWithRadialUses(stock);
        }
        var original = JsonSerializer.Serialize(source);
        var originalVolume = 10 * (191 + 9 * Math.PI / 4);
        var shellVolume = originalVolume - 8 * (156 + Math.PI);
        await Assert.That(stock.GetVolume(1e-8)).IsEqualTo(originalVolume).Within(1e-6);

        var record = BrepOperations.Shell(source, -1, [sourceOpening]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(shellVolume).Within(1e-6);
        if (!placed)
        {
            var direct = stock.Shell(-1, [sourceOpening]);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(direct)))
                .IsEqualTo(JsonSerializer.Serialize(record));
        }

        var cylinders = result.Faces.ToArray().Select(RoundedTopTestSupport)
            .OfType<CylinderSurface3d>().ToArray();
        await Assert.That(cylinders.Length).IsEqualTo(2);
        foreach (var cylinder in cylinders)
        {
            var center = frame.ToLocal(cylinder.Frame.Origin);
            await Assert.That(center.X).IsEqualTo(17d).Within(1e-7);
            await Assert.That(center.Z).IsEqualTo(7d).Within(1e-7);
            await Assert.That(cylinder.Frame.ZAxis.Cross(frame.YAxis).Length).IsLessThan(1e-7);
        }
        await Assert.That(cylinders.Min(cylinder => cylinder.Radius)).IsEqualTo(2d).Within(1e-7);
        await Assert.That(cylinders.Max(cylinder => cylinder.Radius)).IsEqualTo(3d).Within(1e-7);

        var bridge = Enumerable.Range(0, result.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => RoundedTopTestSupport(result.GetFace(id)) is PlanarSurface3d &&
                BridgeBounds(RoundedTopBoundaryBounds(result, id, frame)));
        var edges = result.GetFaceEdgeIds(bridge);
        await Assert.That(edges.Length).IsEqualTo(4);
        await Assert.That(edges.Count(edge => BridgeRail(result, edge, frame, 9))).IsEqualTo(1);
        await Assert.That(edges.Count(edge => BridgeRail(result, edge, frame, 10))).IsEqualTo(1);
        foreach (var id in edges)
            await Assert.That(RoundedTopLiftError(result, id)).IsLessThan(1e-7);

        await CheckOpenShellPoint(result, frame.ToWorld(new Point3d(16.75, 5, 9.5)), outside: true);
        await CheckOpenShellPoint(result, frame.ToWorld(new Point3d(17.25, 5, 9.5)), outside: false);
        await CheckRoundedTopHistory(source, stock, sourceOpening, record, result, bridge, frame);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Keeps the established planar opening and refuses a rounded top whose inset circle collapses.</summary>
    [Test]
    public async Task Should_preserve_the_opening_admission_controls_beside_a_rounded_top()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 10);
        var flat = box.Shell(-1, [FindRoundedTopPlane(box, 10)]);
        await Assert.That(flat.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(flat.GetVolume(1e-8)).IsEqualTo(704d).Within(1e-6);

        var (source, top) = CreateRoundedTopOpeningStock();
        var rounded = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(() => BrepOperations.Shell(source, -3, [top])).Throws<NotSupportedException>();
        var unrelated = FindRoundedTopPlane(rounded, 0);
        await Assert.That(() => BrepOperations.Shell(source, -1, [unrelated])).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.ShellWithHistory(source, -1, [unrelated])).Throws<NotSupportedException>();
    }

    private static async Task CheckRoundedTopHistory(BrepRecord source, Brep stock, BrepFaceId opening, BrepRecord ordinary,
        Brep result, BrepFaceId bridge, Frame3d frame)
    {
        var tracked = BrepOperations.ShellWithHistory(source, -1, [opening]);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        var history = tracked.History;
        history.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(stock.Faces.Length, stock.Edges.Length)]);

        (int Axis, double Outer, double Inner)[] planes = [(0, 0, 1), (0, 20, 19), (1, 0, 1), (1, 10, 9), (2, 0, 1)];
        foreach (var (axis, outer, inner) in planes)
        {
            var original = Plane(stock, axis, outer);
            await FaceOrigin(Plane(result, axis, outer), BrepHistoryFaceOrigin.Face(0, original.Index), BrepHistoryChange.Kept);
            await FaceOrigin(Plane(result, axis, inner), BrepHistoryFaceOrigin.Offset(0, original.Index), BrepHistoryChange.Generated);
        }
        var round = Cylinder(stock, 3);
        await FaceOrigin(Cylinder(result, 3), BrepHistoryFaceOrigin.Face(0, round.Index), BrepHistoryChange.Kept);
        await FaceOrigin(Cylinder(result, 2), BrepHistoryFaceOrigin.Offset(0, round.Index), BrepHistoryChange.Generated);
        var collar = Plane(result, 2, 10);
        await FaceOrigin(collar, BrepHistoryFaceOrigin.Face(0, opening.Index), BrepHistoryChange.Kept);
        var tangent = stock.GetFaceEdgeIds(opening).Intersect(stock.GetFaceEdgeIds(round)).Single();
        await FaceOrigin(bridge, BrepHistoryFaceOrigin.Edge(0, tangent.Index), BrepHistoryChange.Generated);
        await Assert.That(history.Faces.Count(face => face.Origins.Length == 1 &&
            face.Origins[0] == BrepHistoryFaceOrigin.Face(0, opening.Index))).IsEqualTo(1);
        await Assert.That(history.Faces.Any(face => face.Origins.Contains(BrepHistoryFaceOrigin.Offset(0, opening.Index)))).IsFalse();

        foreach (var edge in result.GetFaceEdgeIds(bridge))
        {
            await EdgeOwners(edge);
            if (BridgeRail(result, edge, frame, 9) || BridgeRail(result, edge, frame, 10))
                await EdgeOrigin(edge, tangent);
        }
        var sourceRim = stock.GetFaceEdgeIds(opening);
        foreach (var edge in result.GetFaceEdgeIds(collar))
        {
            await EdgeOwners(edge);
            var bounds = EdgeBounds(result, edge);
            if (At(bounds, 0, 17))
            {
                await EdgeOrigin(edge, tangent);
                continue;
            }
            var side = planes.Single(item => item.Axis != 2 &&
                (At(bounds, item.Axis, item.Outer) || At(bounds, item.Axis, item.Inner)));
            var original = sourceRim.Single(id => At(EdgeBounds(stock, id), side.Axis, side.Outer));
            await EdgeOrigin(edge, original);
        }

        async Task FaceOrigin(BrepFaceId face, BrepHistoryFaceOrigin origin, BrepHistoryChange change)
        {
            var observed = history.Faces[face.Index];
            await Assert.That(observed.Origins.SequenceEqual([origin])).IsTrue();
            await Assert.That(observed.Change).IsEqualTo(change);
        }

        async Task EdgeOrigin(BrepEdgeId edge, BrepEdgeId original) =>
            await Assert.That(history.Edges[edge.Index].Origins.SequenceEqual(
                [new BrepHistoryEdgeOrigin.Edge(0, original.Index)])).IsTrue();

        async Task EdgeOwners(BrepEdgeId edge)
        {
            var faces = result.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face.Index).Distinct().Order();
            await Assert.That(history.Edges[edge.Index].Faces.SequenceEqual(faces)).IsTrue();
        }

        BrepFaceId Plane(Brep body, int axis, double level)
        {
            var matches = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
                OnPlane(body.GetFace(id).Surface, axis, level) && At(RoundedTopBoundaryBounds(body, id, frame), axis, level)).ToArray();
            return matches is [var face] ? face : throw new InvalidOperationException(
                $"Expected one face at local {("XYZ"[axis])}={level:R}, observed [{string.Join(",", matches.Select(id => id.Index))}].");
        }

        bool OnPlane(BSplineSurface surface, int axis, double level)
        {
            // Positive rational weights keep the surface in the local control hull through rigid placement.
            foreach (var weight in surface.Weights)
                if (!(weight > 0 && double.IsFinite(weight)))
                    return false;
            foreach (var point in surface.ControlPoints)
                if (!NearRoundedTop(Coordinate(frame.ToLocal(point), axis), level))
                    return false;
            return true;
        }

        static BrepFaceId Cylinder(Brep body, double radius) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => RoundedTopTestSupport(body.GetFace(id)) is CylinderSurface3d cylinder && NearRoundedTop(cylinder.Radius, radius));

        Bounds3d EdgeBounds(Brep body, BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return new Bounds3d(frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min)))
                .Include(frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(.5))))
                .Include(frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max)));
        }

        static bool At(Bounds3d bounds, int axis, double level) =>
            NearRoundedTop(Coordinate(bounds.Min, axis), level) && NearRoundedTop(Coordinate(bounds.Max, axis), level);

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };
    }

    private static (BrepRecord Record, BrepFaceId Opening) CreateRoundedTopOpeningStock()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 10, 10);
        var edge = Enumerable.Range(0, box.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var model = box.GetEdge(id);
            var point = model.Curve.Evaluate(model.Interval.Evaluate(.5));
            return NearRoundedTop(point.X, 20) && NearRoundedTop(point.Y, 5) && NearRoundedTop(point.Z, 10);
        });
        if (!BrepOperations.TryRoundBoxEdge(BrepConverter.ToRecordWithRadialUses(box), edge, 3, out var record, out _))
            throw new InvalidOperationException("The pinned rounded source could not be constructed.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        return (record, FindRoundedTopPlane(stock, 10));
    }

    private static BrepFaceId FindRoundedTopPlane(Brep body, double z) => Enumerable.Range(0, body.Faces.Length)
        .Select(i => new BrepFaceId(i)).Single(id =>
        {
            var bounds = RoundedTopBoundaryBounds(body, id, Frame3d.Identity);
            return NearRoundedTop(bounds.Min.Z, z) && NearRoundedTop(bounds.Max.Z, z) &&
                RoundedTopTestSupport(body.GetFace(id)) is PlanarSurface3d;
        });

    private static ISurface3d? RoundedTopTestSupport(BrepFace face) => face.Plane is { } plane ? plane :
        face.Surface.TryRecognizeAnalyticSupport(0, out var recognition) && recognition.IsCertified ? recognition.Support : null;

    private static Bounds3d RoundedTopBoundaryBounds(Brep body, BrepFaceId face, Frame3d frame)
    {
        var bounds = Bounds3d.Empty;
        foreach (var id in body.GetFaceEdgeIds(face))
        {
            var edge = body.GetEdge(id);
            for (var i = 0; i <= 4; i++)
                bounds = bounds.Include(frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d))));
        }
        return bounds;
    }

    private static bool BridgeBounds(Bounds3d bounds) =>
        NearRoundedTop(bounds.Min.X, 17) && NearRoundedTop(bounds.Max.X, 17) &&
        NearRoundedTop(bounds.Min.Y, 1) && NearRoundedTop(bounds.Max.Y, 9) &&
        NearRoundedTop(bounds.Min.Z, 9) && NearRoundedTop(bounds.Max.Z, 10);

    private static bool BridgeRail(Brep body, BrepEdgeId id, Frame3d frame, double z)
    {
        var edge = body.GetEdge(id);
        var a = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min));
        var b = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max));
        return NearRoundedTop(a.X, 17) && NearRoundedTop(b.X, 17) && NearRoundedTop(a.Z, z) && NearRoundedTop(b.Z, z) &&
            NearRoundedTop(Math.Min(a.Y, b.Y), 1) && NearRoundedTop(Math.Max(a.Y, b.Y), 9);
    }

    private static double RoundedTopLiftError(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        var uses = body.GetRadialEdgeUses(id);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return double.PositiveInfinity;
        var maximum = 0d;
        foreach (var use in uses)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
            for (var i = 0; i <= 4; i++)
            {
                var fraction = i / 4d;
                var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                var surface = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                maximum = Math.Max(maximum, surface.OffsetFrom(point).Length);
            }
        }
        return maximum;
    }

    private static bool NearRoundedTop(double actual, double expected) => Math.Abs(actual - expected) <= 1e-7;
}
