// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the plain equal-setback open tube cases of solidcore-ops/tests/blend.rs (core #3429).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenTubeChamferTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments("two-shell", 2d)]
    [Arguments("two-shell", 5d)]
    [Arguments("two-shell", 9d)]
    [Arguments("two-shell", 20d)]
    [Arguments("square", 2d)]
    [Arguments("square", 5d)]
    [Arguments("square", 9d)]
    [Arguments("square", 20d)]
    [Arguments("arc-rim", 2d)]
    [Arguments("arc-rim", 5d)]
    [Arguments("arc-rim", 9d)]
    [Arguments("arc-rim", 20d)]
    public async Task Should_chamfer_the_shared_open_ruling_and_keep_original_rims(string shape, double setback)
    {
        var input = ReadStock(shape);
        var before = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var selected = Pick(source);
        var expected = source.GetSurfaceArea(1e-9) + (Math.Sqrt(2) - 2) * setback * 10;
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, selected, setback, out var kernel, out var face, Tolerance)).IsTrue();
        if (kernel is null)
            throw new InvalidOperationException("The ordinary kernel path must build the open sheet.");
        await Assert.That(kernel.GetSurfaceArea(1e-9)).IsEqualTo(expected).Within(expected * 1e-9);
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, selected, setback, out var published, out var made, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made).IsEqualTo(face);
        await Assert.That(made).IsEqualTo(new BrepFaceId(source.Faces.Length));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (published is null)
            throw new InvalidOperationException("The ordinary portable path must return the bevel face.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The bevel must survive portable exchange.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length))
            .IsEqualTo((source.Faces.Length + 1, source.Edges.Length + 3, source.Vertices.Length + 2, source.Loops.Length + 1));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That(result.Shells.Length).IsEqualTo(source.Shells.Length);
        await Assert.That(result.GetSurfaceArea(1e-9)).IsEqualTo(expected).Within(expected * 1e-9);
        var bevel = result.GetFace(made);
        if (bevel.Plane is not { } plane || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            throw new InvalidOperationException("The bevel is an oriented affine rectangle.");
        await Assert.That(Math.Abs(normal.X)).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(Math.Abs(normal.Y)).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(normal.Z).IsEqualTo(0d);
        await Assert.That(plane.AxisU.Cross(plane.AxisV).Length).IsEqualTo(setback * Math.Sqrt(2) * 10).Within(1e-10);

        var bevelRims = 0;
        foreach (var id in result.GetFaceEdgeIds(made))
        {
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            if (result.GetRadialEdgeUses(id).Length != 1)
                continue;
            bevelRims++;
            var edge = result.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            await Assert.That((a.Z is 0 or 10) && a.Z == b.Z).IsTrue();
            await Assert.That(a.X + a.Y).IsEqualTo(setback);
            await Assert.That(b.X + b.Y).IsEqualTo(setback);
        }
        await Assert.That(bevelRims).IsEqualTo(2);

        var guide = source.GetEdge(selected);
        var coveredRoundoff = false;
        for (var i = 0; i < result.Vertices.Length; i++)
        {
            var id = new BrepVertexId(i);
            if (i < source.Vertices.Length && id != guide.StartVertex && id != guide.EndVertex)
            {
                await Assert.That(JsonSerializer.Serialize(exchanged.Vertices[i])).IsEqualTo(JsonSerializer.Serialize(input.Vertices[i]));
                continue;
            }
            var zone = result.GetVertex(id).Tolerance;
            await Assert.That(zone >= 0 && zone <= Tolerance / 8).IsTrue();
            coveredRoundoff |= zone > 0;
        }
        if (setback is 2 or 9)
            await Assert.That(coveredRoundoff).IsTrue();

        var clipped = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == selected)
                continue;
            var old = source.GetEdge(id);
            if (old.StartVertex != guide.StartVertex && old.StartVertex != guide.EndVertex &&
                old.EndVertex != guide.StartVertex && old.EndVertex != guide.EndVertex)
            {
                await Assert.That(JsonSerializer.Serialize(exchanged.Edges[i])).IsEqualTo(JsonSerializer.Serialize(input.Edges[i]));
                continue;
            }
            clipped++;
            var edge = result.GetEdge(id);
            var oldStartsAtGuide = old.StartVertex == guide.StartVertex || old.StartVertex == guide.EndVertex;
            var interval = oldStartsAtGuide ? new ParameterInterval(setback / 80, 1) : new(0, 1 - setback / 80);
            await Assert.That(edge.Interval).IsEqualTo(interval);
            await Assert.That(JsonSerializer.Serialize(CurveConverter.ToRecord(edge.Curve)))
                .IsEqualTo(JsonSerializer.Serialize(CurveConverter.ToRecord(old.Curve)));
            await Assert.That(result.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            var original = source.GetRadialEdgeUses(id).ToArray().Single();
            var kept = result.GetRadialEdgeUses(id).ToArray().Single();
            await Assert.That(kept).IsEqualTo(original);
            var originalUv = ReadTrim(source, original).ParameterCurve;
            var keptUv = ReadTrim(result, kept).ParameterCurve;
            await Assert.That((keptUv.DomainStart, keptUv.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
            foreach (var station in new[] { interval.Min, interval.Midpoint, interval.Max })
                await Assert.That(keptUv.Evaluate(station)).IsEqualTo(originalUv.Evaluate(station));
        }
        await Assert.That(clipped).IsEqualTo(4);
        if (shape == "two-shell")
        {
            var heldShell = Enumerable.Range(0, input.Shells.Length).Single(i => input.Shells[i].Faces.Select(use => use.Face).Distinct().Count() == 1);
            await Assert.That(JsonSerializer.Serialize(exchanged.Shells[heldShell])).IsEqualTo(JsonSerializer.Serialize(input.Shells[heldShell]));
            var heldFace = input.Shells[heldShell].Faces[0].Face;
            var heldLoop = input.Faces[heldFace].Loops.Single();
            await Assert.That(JsonSerializer.Serialize(exchanged.Faces[heldFace])).IsEqualTo(JsonSerializer.Serialize(input.Faces[heldFace]));
            await Assert.That(JsonSerializer.Serialize(exchanged.Loops[heldLoop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[heldLoop]));
        }
    }

    [Test]
    [Arguments(2d)]
    [Arguments(5d)]
    [Arguments(9d)]
    [Arguments(20d)]
    public async Task Should_chamfer_the_two_shell_ruling_with_equal_distances_on_either_named_support(double setback)
    {
        var input = ReadStock("two-shell");
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));
        var selected = Pick(source);
        var leans = source.GetRadialEdgeUses(selected).ToArray().Select(use =>
        {
            var face = source.GetFace(use.Face);
            if (!source.TryGetFaceNormalAtEdge(new(use.Face, face.FirstSideIsReversed), selected, out var frame))
                throw new InvalidOperationException("Each incident face must provide its normal at the original ruling.");
            return (use.Face, Lean: frame.Normal.Direction.X);
        }).OrderByDescending(pair => pair.Lean).ToArray();
        await Assert.That(leans.Length).IsEqualTo(2);
        await Assert.That((leans[0].Lean, leans[1].Lean)).IsEqualTo((0d, -1d));

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, selected, setback, out var ordinary, out var ordinaryFace, Tolerance)).IsTrue();
        if (ordinary is null)
            throw new InvalidOperationException("The shared ruling must admit a plain equal-setback bevel.");
        var expected = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(ordinary));
        foreach (var (support, _) in leans)
        {
            await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, selected, support, ChamferSize.FromSetbacks(setback, setback),
                out var named, out var namedFace, Tolerance)).IsTrue();
            if (named is null)
                throw new InvalidOperationException("The incident face must admit the named equal-setback bevel.");
            await Assert.That(namedFace).IsEqualTo(ordinaryFace);
            var exchange = BrepConverter.ToRecordWithRadialUses(named);
            exchange.ValidateTopology(requireMatchingTrimParameters: true);
            var strict = BrepConverter.ToKernel(exchange, validateTopology: true);
            await Assert.That(strict.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(JsonSerializer.Serialize(exchange)).IsEqualTo(expected);
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
    }

    [Test]
    public async Task Should_require_an_incident_named_support_and_two_equal_distances_on_the_sheet()
    {
        var input = ReadStock("two-shell");
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source));
        var selected = Pick(source);
        var incident = source.GetRadialEdgeUses(selected)[0].Face;
        var foreign = new BrepFaceId(input.Shells.Single(shell => shell.Faces.Select(use => use.Face).Distinct().Count() == 1).Faces[0].Face);
        await Check(foreign, ChamferSize.FromSetbacks(5, 5));
        await Check(incident, ChamferSize.FromSetbacks(5, Math.BitIncrement(5)));
        await Check(incident, ChamferSize.FromDistanceAndAngle(5, Math.PI / 4));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);

        async Task Check(BrepFaceId support, ChamferSize size)
        {
            await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, selected, support, size, out var result, out _, Tolerance)).IsFalse();
            await Assert.That(result).IsNull();
        }
    }

    [Test]
    public async Task Should_refuse_the_native_oversize_setback_atomically()
    {
        var stock = ReadStock("two-shell");
        await CheckRefusal(stock, 85);
    }

    [Test]
    [Arguments("two-shell")]
    [Arguments("square")]
    public async Task Should_report_the_original_sheet_wall_width_and_verify_its_retry_on_the_same_record(string shape)
    {
        var input = ReadStock(shape);
        var snapshot = JsonSerializer.Serialize(input);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var selected = Pick(source);
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, selected, 85, out var oversized, out _,
            out var refusal)).IsFalse();
        await Assert.That(oversized).IsNull();
        if (refusal is not BrepOpenChamferRefusal.RailLeavesFace { RetrySetback: { } retry } width)
            throw new InvalidOperationException("The original opposite ruling must prove the width and a usable setback.");
        await Assert.That(width.Edge).IsEqualTo(selected);
        await Assert.That(width.SupportWidth).IsEqualTo(80d);
        await Assert.That(source.GetRadialEdgeUses(selected).ToArray().Any(use => use.Face == width.Support)).IsTrue();
        await Assert.That(source.GetFaceEdgeIds(width.Support).Contains(width.Boundary)).IsTrue();
        var guide = source.GetEdge(selected);
        var boundary = source.GetEdge(width.Boundary);
        await Assert.That(guide.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(boundary.Interval).IsEqualTo(guide.Interval);
        await Assert.That(guide.Curve.Evaluate(guide.Interval.Midpoint)).IsEqualTo(new Point3d(0, 0, 5));
        var far = boundary.Curve.Evaluate(boundary.Interval.Midpoint);
        await Assert.That(far == new Point3d(0, 80, 5) || far == new Point3d(80, 0, 5)).IsTrue();
        var originalUse = source.GetRadialEdgeUses(width.Boundary).ToArray().Single(use => use.Face == width.Support);
        var originalUv = ReadTrim(source, originalUse).ParameterCurve;
        await Assert.That((originalUv.DomainStart, originalUv.DomainEnd)).IsEqualTo((0d, 1d));
        var uv = originalUv.Evaluate(.5);
        await Assert.That(source.GetFace(width.Support).Surface.Evaluate(uv.X, uv.Y)).IsEqualTo(far);

        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, selected, 85, out var kernel, out _,
            out var kernelRefusal, Tolerance)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(kernelRefusal is BrepOpenChamferRefusal.RailLeavesFace core && core == width).IsTrue();
        await Assert.That(shape == "two-shell" ? retry is > 30d and < 40d : retry is > 79d and < 80d).IsTrue();

        await Assert.That(BrepOperations.TryChamferOpenEdge(input, selected, retry, out var fitted, out _, out var fitRefusal)).IsTrue();
        await Assert.That(fitRefusal).IsNull();
        if (fitted is null)
            throw new InvalidOperationException("The unchanged original record must accept the reported setback.");
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(fitted)) ??
            throw new InvalidOperationException("The retry must survive strict exchange.");
        exchange.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(exchange, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That(restored.Shells.Length).IsEqualTo(source.Shells.Length);
        await Assert.That(restored.GetSurfaceArea(1e-9)).IsEqualTo(source.GetSurfaceArea(1e-9) + (Math.Sqrt(2) - 2) * retry * 10).Within(1e-8);

        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, selected, 20, out _, out _, out var within)).IsTrue();
        await Assert.That(within).IsNull();
        if (shape == "two-shell")
        {
            foreach (var belowWidth in new[] { 40d, 50d })
            {
                await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, selected, belowWidth, out var noClearance,
                    out _, out var unrelated)).IsFalse();
                await Assert.That(noClearance).IsNull();
                await Assert.That(unrelated).IsNull();
            }
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_a_closed_rim_that_intersects_the_swept_bevel()
    {
        var stock = ReadStock("two-shell", intersectingRim: true);
        // The circle centred at (10,10) meets x+y=20 twice, both within the bevel's active section.
        await CheckRefusal(stock, 20);
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(BrepOperations.TryChamferOpenEdge(stock, Pick(body), 5, out _, out _, out _)).IsTrue();
    }

    private static async Task CheckRefusal(BrepRecord stock, double setback)
    {
        var before = JsonSerializer.Serialize(stock);
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        var edge = Pick(body);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, edge, setback, out var kernel, out _, Tolerance)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdge(stock, edge, setback, out var result, out _, out _)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    private static BrepRecord ReadStock(string shape, bool intersectingRim = false)
    {
        var profile = shape == "arc-rim"
            ? new[] { Line(0, 80, 0, 0), Line(0, 0, 80, 0), Arc(80, 40, 40, -Math.PI / 2, Math.PI / 2) }
            : new[] { Line(0, 0, 80, 0), Line(80, 0, 80, 80), Line(80, 80, 0, 80), Line(0, 80, 0, 0) };
        var tube = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 10, capEnds: false));
        if (shape != "two-shell")
            return tube;
        var section = intersectingRim ? Arc(10, 10, 2, 0, Math.Tau) : Arc(35, 35, 15, 0, Math.Tau);
        var inner = BrepPrimitives.CreateLinearSweep([section], new(0, 0, 1), 10, capEnds: false);
        return BrepOperations.Sew([tube, BrepConverter.ToRecordWithRadialUses(inner)], 1e-6).Body;

        static BSplineCurve Line(double x0, double y0, double x1, double y1) => new LineSegment3d(new(x0, y0, 0), new(x1, y1, 0)).ToBSplineCurve();
        static BSplineCurve Arc(double x, double y, double radius, double start, double stop) =>
            new CircularArc3d(new(Frame3d.Identity.Translate(new(x, y, 0)), radius), start, stop).ToBSplineCurve();
    }

    private static BrepEdgeId Pick(Brep body) => body.ClosestEdgeTo(new(0, 0, 5))?.Edge ??
        throw new InvalidOperationException("The shared tube ruling must remain selectable.");

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
}
