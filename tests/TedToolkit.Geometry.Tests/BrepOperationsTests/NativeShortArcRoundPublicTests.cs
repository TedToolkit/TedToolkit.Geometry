// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks the closed candidate for the native #17511 public round.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortArcRoundPublicTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_close_the_five_top_rounds_and_preserve_the_original_floor_and_upright_clocks(
        bool reverse, bool managedSweep)
    {
        var (input, source, native, past) = await ReadInput(managedSweep);
        var selected = ReadSelection(source, reverse, 8);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(7400 + 250 * Math.PI).Within(1e-9);
        if (!ExactRoundBuilder.TryPrepareShortArcRoundCrossing(source, selected, Tolerance, default, out var preparation))
            throw new InvalidOperationException("The original closed rim must prepare.");
        await Assert.That(ExactRoundBuilder.TryRoundShortArcTopPerimeter(source, selected, Tolerance, default, out var rounded, out var made))
            .IsTrue();
        var result = rounded ?? throw new InvalidOperationException("The prepared five-arm round must close.");
        await Assert.That(made.Select(id => id.Index).SequenceEqual(Enumerable.Range(7, 5))).IsTrue();
        var exported = BrepConverter.ToRecordWithRadialUses(result);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(exported)) ??
            throw new InvalidOperationException("The result must survive exchange.");
        var body = Strict(record);
        var expectedPickOrder = selected.Select(round => made[Array.FindIndex(preparation.Arms, arm => arm.Guide == round.Edge)]).ToArray();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, selected.Select(round => round.Edge).ToArray(), 8,
            out var kernel, out var kernelFaces, Tolerance)).IsTrue();
        await Assert.That(kernelFaces.SequenceEqual(expectedPickOrder)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selected, out var portable, out var portableFaces,
            out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(portableFaces.SequenceEqual(made)).IsTrue();
        if (kernel is null || portable is null)
            throw new InvalidOperationException("Both ordinary entries must publish the same complete short-arc solid.");
        var closed = JsonSerializer.Serialize(record);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(closed);
        await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(closed);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((12, 25, 15, 12));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        // Integrate the exact five-segment offset profile over z. Its rounded upper
        // eight units sweep sections with setback 8(1 − cos(theta)).
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(6846.9845616344).Within(1e-5);
        var label = body.GetFace(made[0]).SurfaceLabel as TorusFaceLabel ??
            throw new InvalidOperationException("The arc carries the retained positive-radius segment of a torus.");
        await Assert.That(label.MajorRadius).IsEqualTo(2d).Within(1e-12);
        await Assert.That(label.MinorRadius).IsEqualTo(8d);
        await Assert.That(made.Skip(1).All(face => body.GetFace(face).SurfaceLabel is CylinderFaceLabel { Radius: 8d })).IsTrue();
        await Assert.That(body.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(native).Length)).IsLessThan(1e-6);
        await Assert.That(body.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(past).Length)).IsGreaterThan(1);
        await Assert.That(IsMaterial(body, new(15, 12, 5))).IsTrue();
        await Assert.That(IsMaterial(source, new(29.9, 19.9, 9.9))).IsTrue();
        await Assert.That(IsMaterial(body, new(29.9, 19.9, 9.9))).IsFalse();

        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        var floor = input.Faces[preparation.Floor.Index].Loops.Single();
        await Assert.That(JsonSerializer.Serialize(record.Loops[floor])).IsEqualTo(JsonSerializer.Serialize(input.Loops[floor]));
        foreach (var arm in preparation.Arms)
        {
            var old = input.Edges[arm.Upright.Index];
            var retained = record.Edges[arm.Upright.Index];
            await Assert.That(JsonSerializer.Serialize(retained.Curve)).IsEqualTo(JsonSerializer.Serialize(old.Curve));
            await Assert.That((retained.StartVertex, retained.EndVertex, retained.Tolerance))
                .IsEqualTo((old.StartVertex, old.EndVertex, old.Tolerance));
            var active = new ParameterInterval(retained.Start, retained.End);
            var original = new ParameterInterval(old.Start, old.End);
            await Assert.That(active.IsContainedBy(original) && active.Length < original.Length).IsTrue();
            await Assert.That(body.GetVertex(arm.OriginalCorner).Point.Z).IsEqualTo(2d).Within(1e-12);
            await Assert.That(body.TryBoundEdgeTrimGap(arm.Upright, Tolerance, out _)).IsTrue();
            await Assert.That(JsonSerializer.Serialize(record.Edges[arm.Bottom.Index]))
                .IsEqualTo(JsonSerializer.Serialize(input.Edges[arm.Bottom.Index]));
            var prior = old.Uses ?? throw new InvalidOperationException("The original upright has two directed uses.");
            var after = retained.Uses ?? throw new InvalidOperationException("The retained upright must keep its two uses.");
            foreach (var use in prior)
            {
                var match = after.Single(value => value.Face == use.Face && value.LoopIndex == use.LoopIndex && value.IsUpper == use.IsUpper);
                var beforeTrim = Trim(input, use);
                var afterTrim = Trim(record, match);
                await Assert.That(JsonSerializer.Serialize(afterTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(beforeTrim.ParameterCurve));
                await Assert.That(afterTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(active.Min, active.Max));
            }
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_decline_an_incomplete_rim_invalid_radius_and_attributed_retired_guide()
    {
        var (input, source, _, _) = await ReadInput(false);
        var selected = ReadSelection(source, false, 8);
        var key = selected[2].Edge.Index;
        var attributed = input with { Edges = input.Edges.SetItem(key, input.Edges[key] with { MassAttribute = new(2, .5) }) };
        var original = JsonSerializer.Serialize(input);
        var changed = JsonSerializer.Serialize(attributed);
        var withMass = Strict(attributed);
        foreach (var attempt in new[] { (source, selected[..^1]), (source, ReadSelection(source, true, 10)), (withMass, selected) })
        {
            await Assert.That(ExactRoundBuilder.TryRoundShortArcTopPerimeter(attempt.Item1, attempt.Item2, Tolerance, default,
                out var result, out var faces)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.Length).IsEqualTo(0);
        }
        foreach (var attempt in new[] { (input, source, ReadSelection(source, true, 10)), (attributed, withMass, selected) })
        {
            var picks = attempt.Item3.Select(round => round.Edge).ToArray();
            await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(attempt.Item2, picks, attempt.Item3[0].Radius,
                out var kernel, out var kernelFaces, Tolerance)).IsFalse();
            await Assert.That(kernel).IsNull();
            await Assert.That(kernelFaces.Count).IsEqualTo(0);
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(attempt.Item1, attempt.Item3, out var portable,
                out var portableFaces, out _)).IsFalse();
            await Assert.That(portable).IsNull();
            await Assert.That(portableFaces.IsEmpty).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(original);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(withMass))).IsEqualTo(changed);
    }

    private static BrepEdgeRound[] ReadSelection(Brep source, bool reverse, double radius)
    {
        var half = Math.Sqrt(.5) * 10;
        Point3d[] sites = [new(15, 0, 10), new(30, 10, 10), new(20 + half, 20 + half, 10), new(10, 27, 10), new(0, 12, 10)];
        if (reverse)
            Array.Reverse(sites);
        return sites.Select(site => new BrepEdgeRound(source.ClosestEdgeTo(site)?.Edge ??
            throw new InvalidOperationException("All five guides must remain pickable in the original stock."), radius)).ToArray();
    }

    private static async Task<(BrepRecord Record, Brep Body, Point3d Native, Point3d Past)> ReadInput(bool managedSweep)
    {
        var (original, rows) = await SolidCoreReference.ReadRecord("mixed_corner_rail_predictor",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_PREDICTOR_REFERENCE", "short-arc-body");
        var authored = managedSweep ? BrepConverter.ToRecordWithRadialUses(CreateManagedSweep()) : BrepConverter.FromSolidCoreRecord(original);
        var input = BrepConverter.ToRecordWithRadialUses(Strict(authored));
        var row = rows["short-arc"];
        return (input, Strict(input), new(row[0], row[1], row[2]), new(row[3], row[4], row[5]));
    }

    private static Brep CreateManagedSweep()
    {
        var arc = new CircularArc3d(new(Frame3d.Identity.Translate(new(20, 20, 0)), 10), 0, Math.PI / 2).ToBSplineCurve();
        return BrepPrimitives.CreateLinearSweep(
            [Line(0, 0, 30, 0), Line(30, 0, 30, 20), arc, Line(20, 30, 0, 24), Line(0, 24, 0, 0)], new(0, 0, 1), 10);

        static BSplineCurve Line(double a, double b, double c, double d) =>
            new LineSegment3d(new(a, b, 0), new(c, d, 0)).ToBSplineCurve();
    }

    private static bool IsMaterial(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        !body.GetRegion(region).IsVoid;

    private static TrimRecord Trim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static Brep Strict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
