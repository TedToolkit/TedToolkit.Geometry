// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the prepared chord in solidcore-ops/tests/blend.rs,
// rounds_meet_a_chord_round_at_a_chamfered_notch, on its unmodified C10 stock.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeChamferedNotchChordRoundTests
{
    private const double Proof = 1e-8;
    private static readonly double ChordRadius = 6 / Math.Sqrt(2);

    [Test]
    public async Task Should_form_the_chord_cylinder_between_the_original_chamfer_and_roof()
    {
        var (stock, original, guide, chamfer) = ReadStock();
        var source = JsonSerializer.Serialize(stock);
        var radius = ChordRadius;
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(original, guide, radius, out var direct, out var directFace)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(guide, radius)], out var rounded,
            out var made, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(made[0]).IsEqualTo(directFace);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(source);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded))
            ?? throw new InvalidOperationException("The chord must survive strict record exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((11, 25, 16, 11));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();

        // Integrate the new notch material's height, 10 - y, over the square
        // of side R with the quarter disk around (R,R) removed.
        var area = radius * radius * (1 - Math.PI / 4);
        var moment = radius * radius * radius * (5d / 6 - Math.PI / 4);
        var expected = 6500 + 10 * area - moment;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expected).Within(1e-7);
        await Assert.That(direct!.GetVolume(1e-9)).IsEqualTo(expected).Within(1e-7);
        await Assert.That(IsMaterial(original, new(.3, .3, 5))).IsFalse();
        await Assert.That(IsMaterial(body, new(.3, .3, 5))).IsTrue();
        await Assert.That(IsMaterial(body, new(.3, .3, .1))).IsFalse();
        await Assert.That(IsMaterial(body, new(2, 2, 5))).IsFalse();

        var wall = body.GetFace(made[0]);
        var label = wall.SurfaceLabel as CylinderFaceLabel ?? throw new InvalidOperationException("A chord round requires its cylinder.");
        await Assert.That(label.Frame.Origin).IsEqualTo(new Point3d(radius, radius, 0));
        await Assert.That(label.Radius).IsEqualTo(radius).Within(1e-12);
        await Assert.That(wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius))).IsTrue();
        var sides = body.GetLoop(wall.Loops[0]).Edges.ToArray();
        await Assert.That(sides.Length).IsEqualTo(4);
        var oblique = sides.Select(use => use.Edge).Single(id => body.GetEdge(id).CurveLabel is Ellipse3d);
        var level = sides.Select(use => use.Edge).Single(id => body.GetEdge(id).CurveLabel is Circle3d);
        var lower = body.GetEdge(oblique);
        var upper = body.GetEdge(level);
        await Assert.That(lower.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(upper.Interval).IsEqualTo(new ParameterInterval(0, 1));
        var lowFrom = lower.Curve.Evaluate(0);
        var lowTo = lower.Curve.Evaluate(1);
        var highFrom = upper.Curve.Evaluate(0);
        var highTo = upper.Curve.Evaluate(1);
        await Assert.That(lowFrom).IsEqualTo(new Point3d(0, radius, radius));
        await Assert.That(lowTo).IsEqualTo(new Point3d(radius, 0, 0));
        await Assert.That(highFrom).IsEqualTo(new Point3d(0, radius, 10));
        await Assert.That(highTo).IsEqualTo(new Point3d(radius, 0, 10));
        await Assert.That(highTo.OffsetFrom(highFrom).Length).IsEqualTo(6).Within(1e-12);

        var diagonal = radius - 3;
        var obliqueMiddle = lower.Curve.Evaluate(.5);
        await Assert.That(obliqueMiddle.OffsetFrom(new(diagonal, diagonal, diagonal)).Length).IsLessThan(1e-12);
        foreach (var fraction in new[] { 0d, .125, .25, .5, .75, .875, 1d })
        {
            await CheckSection(lower.Curve.Evaluate(fraction), sloped: true);
            await CheckSection(upper.Curve.Evaluate(fraction), sloped: false);
        }
        foreach (var use in sides)
            await CheckPair(use.Edge);
        await Assert.That(body.GetRadialEdgeUses(oblique).ToArray().Any(use => use.Face == chamfer)).IsTrue();

        for (var i = 0; i < original.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var initial = original.GetFace(id);
            var kept = body.GetFace(id);
            await Assert.That(PlaneBasis(kept)).IsEqualTo(PlaneBasis(initial));
            if (id != chamfer)
                await Assert.That(kept.ModeledDomain).IsEqualTo(initial.ModeledDomain);
        }
        var priorBevel = original.GetFace(chamfer).ModeledDomain!.Value;
        var keptBevel = body.GetFace(chamfer).ModeledDomain!.Value;
        await Assert.That((keptBevel.Min.X, keptBevel.Min.Y, keptBevel.Max.Y)).IsEqualTo((priorBevel.Min.X, priorBevel.Min.Y, priorBevel.Max.Y));
        await Assert.That(keptBevel.Max.X).IsEqualTo(priorBevel.Max.X + radius).Within(Proof / 64);

        var extension = FindEdge(original, new(-5, 0, 0));
        var before = original.GetEdge(extension);
        var after = body.GetEdge(extension);
        await Assert.That(after.Interval.Min).IsEqualTo(before.Interval.Min);
        await Assert.That(after.Interval.Max).IsEqualTo(1 + radius / 10).Within(1e-12);
        await CheckPair(extension);
        await CheckRetainedClock(extension);
        await CheckClip(FindEdge(original, new(7, 0, 0)), new(0, 1 - radius / 10));
        await CheckClip(FindEdge(original, new(0, 7, 7)), new(radius / 10, 1));
        await CheckClip(FindEdge(original, new(0, 7, 10)), new(0, 1 - radius / 10));
        await CheckClip(FindEdge(original, new(7, 0, 10)), new(radius / 10, 1));

        async Task CheckSection(Point3d p, bool sloped)
        {
            await Assert.That(p.Z).IsEqualTo(sloped ? p.Y : 10).Within(1e-12);
            var x = p.X - radius;
            var y = p.Y - radius;
            await Assert.That(x * x + y * y).IsEqualTo(radius * radius).Within(1e-12);
        }

        async Task CheckClip(BrepEdgeId id, ParameterInterval expected)
        {
            var previous = original.GetEdge(id);
            var kept = body.GetEdge(id);
            await Assert.That(kept.Curve).IsEqualTo(previous.Curve);
            await Assert.That(kept.Interval.Min).IsEqualTo(expected.Min).Within(1e-12);
            await Assert.That(kept.Interval.Max).IsEqualTo(expected.Max).Within(1e-12);
            await CheckPair(id);
            await CheckRetainedClock(id);
        }

        async Task CheckPair(BrepEdgeId id)
        {
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(body.TryBoundEdgeTrimGap(id, Proof, out var gap) && gap <= Proof).IsTrue();
            var window = body.GetEdge(id).Interval;
            foreach (var use in uses)
            {
                var trim = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That((trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd)).IsEqualTo((window.Min, window.Max));
            }
        }

        async Task CheckRetainedClock(BrepEdgeId id)
        {
            var previous = original.GetEdge(id);
            var kept = body.GetEdge(id);
            var from = Math.Max(previous.Interval.Min, kept.Interval.Min);
            var to = Math.Min(previous.Interval.Max, kept.Interval.Max);
            var radial = body.GetRadialEdgeUses(id).ToArray();
            foreach (var use in original.GetRadialEdgeUses(id).ToArray())
            {
                var edited = radial.Single(option => (option.Face, option.LoopIndex, option.IsUpper) == (use.Face, use.LoopIndex, use.IsUpper));
                var oldTrim = original.GetLoop(original.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                var newTrim = body.GetLoop(body.GetFace(edited.Face).Loops[edited.LoopIndex]).GetTrim(edited.TrimIndex).ParameterCurve;
                foreach (var parameter in new[] { from, (from + to) / 2, to })
                {
                    await Assert.That(kept.Curve.Evaluate(parameter).OffsetFrom(previous.Curve.Evaluate(parameter)).Length).IsLessThan(1e-12);
                    await Assert.That(newTrim.Evaluate(parameter).OffsetFrom(oldTrim.Evaluate(parameter)).Length).IsLessThan(1e-12);
                }
            }
        }
    }

    [Test]
    public async Task Should_refuse_when_the_chord_reaches_the_roof_and_the_end_of_the_original_rails()
    {
        var (stock, original, guide, _) = ReadStock();
        var source = JsonSerializer.Serialize(stock);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(original, guide, 10, out var direct, out _)).IsFalse();
        await Assert.That(direct).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, [new(guide, 10)], out var result,
            out var made, out var refusal)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(source);
    }

    private static (BrepRecord Stock, Brep Body, BrepEdgeId Guide, BrepFaceId Chamfer) ReadStock()
    {
        var frame = Frame3d.Identity;
        var box = BrepPrimitives.CreateBox(frame.Translate(new(-10, -10, 0)), 20, 20, 20);
        var notch = BrepPrimitives.CreateBox(frame, 10, 10, 10);
        var original = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(box),
            BrepConverter.ToRecordWithRadialUses(notch), BrepBooleanOperation.Difference);
        var guide = FindEdge(BrepConverter.ToKernel(original, validateTopology: true), new(-5, 10, 0));
        if (!BrepOperations.TryChamferOpenEdge(original, guide, 10, out var stock, out var chamfer, out _))
            throw new InvalidOperationException("The chord fixture requires the native exact C10 stock.");
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        return (stock, body, FindEdge(body, new(0, 0, 5)), chamfer);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        body.ClosestEdgeTo(point) is { Edge: { } edge, Distance: < Proof } ? edge :
            throw new InvalidOperationException("The native pick must lie on its original edge.");

    private static (Point3d, Vector3d, Vector3d) PlaneBasis(BrepFace face)
    {
        var plane = face.Plane ?? throw new InvalidOperationException("The original plane must be retained.");
        return (plane.Origin, plane.AxisU, plane.AxisV);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id) is { IsExterior: false, IsVoid: false };
}
