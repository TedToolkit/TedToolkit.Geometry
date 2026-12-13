// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the crossing rows of blend.rs::a_notch_s_round_and_chamfer_end_across_the_cylinder_s_seam.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCylinderNotchCrossSeamGeometryTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(31.9, 1d, false)]
    [Arguments(31.9, -1d, false)]
    [Arguments(31.9, 1d, true)]
    [Arguments(31.9, -1d, true)]
    [Arguments(32.5, 1d, false)]
    [Arguments(32.5, -1d, false)]
    [Arguments(32.5, 1d, true)]
    [Arguments(32.5, -1d, true)]
    [Arguments(35.13, 1d, false)]
    [Arguments(35.13, -1d, false)]
    [Arguments(35.13, 1d, true)]
    [Arguments(35.13, -1d, true)]
    [Arguments(38.5, 1d, false)]
    [Arguments(38.5, -1d, false)]
    [Arguments(38.5, 1d, true)]
    [Arguments(38.5, -1d, true)]
    [Arguments(39d, 1d, false)]
    [Arguments(39d, -1d, false)]
    [Arguments(39d, 1d, true)]
    [Arguments(39d, -1d, true)]
    public async Task Should_split_one_end_at_the_actual_carrier_on_both_original_cylinder_charts(double degrees, double sign, bool chamfer)
    {
        var (source, input, guide) = Stock(degrees, sign);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length)).IsEqualTo((5, 9, 6, 5));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareCrossedCylinderNotchBlend(source, guide, 1, chamfer, Tolerance,
            default, out var split)).IsTrue();
        if (split is null)
            throw new InvalidOperationException("The original cylinder seam needs two distinct chart lifts at one corner.");
        await Assert.That((split.Cylinder.Index, split.CylinderLoop.Index, split.Floor.Index, split.Wall.Index, split.Seam.Index))
            .IsEqualTo((2, 2, 4, 3, 4));
        await Assert.That((split.CrossesAtStart, split.ConsumedRim.Index, split.HeldRim.Index,
            split.CrossedGenerator.Index, split.OtherGenerator.Index)).IsEqualTo(sign > 0 ? (true, 5, 3, 6, 7) : (false, 3, 5, 7, 6));

        var cylinder = source.GetFace(split.Cylinder);
        var cylinderDomain = cylinder.ModeledDomain ?? cylinder.Surface.ActiveSurfaceBounds;
        var seam = source.GetEdge(split.Seam);
        var initialTip = seam.Curve.Evaluate(seam.Interval.Max);
        await Assert.That(seam.EndVertex).IsEqualTo((BrepVertexId?)split.SeamVertex);
        await Assert.That(initialTip.Z).IsEqualTo(26d).Within(1e-12);
        var setback = Math.Abs(initialTip.Y) - 5;
        var z = chamfer ? 27 - setback : 27 - Math.Sqrt(1 - (1 - setback) * (1 - setback));
        await Assert.That(split.SeamClock.Min).IsEqualTo(seam.Interval.Min);
        await Assert.That(split.SeamClock.Max > seam.Interval.Max && split.SeamClock.Max < seam.Curve.DomainEnd).IsTrue();
        await Assert.That(split.SeamClock.Max).IsEqualTo(z / 30).Within(2e-13);
        var joint = seam.Curve.Evaluate(split.SeamClock.Max);
        await Assert.That(joint.Z).IsEqualTo(z).Within(1e-12);
        await Assert.That(split.FloorToSeam.Curve.ControlPoints[^1]).IsEqualTo(joint);
        await Assert.That(split.SeamToWall.Curve.ControlPoints[0]).IsEqualTo(joint);
        await Assert.That(split.FloorToSeam.Curve.DomainEnd).IsEqualTo(split.SeamToWall.Curve.DomainStart);
        await Assert.That(split.FloorToSeam.BlendTrim.ControlPoints[^1]).IsEqualTo(split.SeamToWall.BlendTrim.ControlPoints[0]);

        var first = split.FloorToSeam.CylinderTrim.ControlPoints[^1];
        var second = split.SeamToWall.CylinderTrim.ControlPoints[0];
        var recordedUses = source.GetRadialEdgeUses(split.Seam).ToArray();
        await Assert.That(recordedUses.Length).IsEqualTo(2);
        var seamUv = new List<Point3d>();
        foreach (var use in recordedUses)
        {
            await Assert.That(use.Face).IsEqualTo(split.Cylinder);
            var trim = source.GetLoop(cylinder.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (trim is not BoundedUvCurve authored)
                throw new InvalidOperationException("The original seam must retain its exposed interval and full authored carrier.");
            await Assert.That((authored.DomainStart, authored.DomainEnd)).IsEqualTo((seam.Interval.Min, seam.Interval.Max));
            seamUv.Add(authored.Source.Evaluate(split.SeamClock.Max));
        }
        await Assert.That(seamUv.ToHashSet().SetEquals([first, second])).IsTrue();
        await Assert.That(first.X).IsEqualTo(second.X);
        await Assert.That((first.Y, second.Y)).IsEqualTo(sign > 0 ? (cylinderDomain.V.Max, cylinderDomain.V.Min) :
            (cylinderDomain.V.Min, cylinderDomain.V.Max));

        var held = source.GetEdge(split.HeldRim);
        await Assert.That(split.HeldRimClock.Min > held.Interval.Min && split.HeldRimClock.Max < held.Interval.Max).IsTrue();
        var firstContact = split.FloorToSeam.Curve.ControlPoints[0];
        var otherContact = split.OtherEnd.Curve.ControlPoints[0];
        await Assert.That(firstContact.Y).IsEqualTo(sign * 6).Within(1e-12);
        await Assert.That(otherContact.Y).IsEqualTo(sign * 6).Within(1e-12);
        await Assert.That(firstContact.Z).IsEqualTo(26d).Within(1e-12);
        await Assert.That(otherContact.Z).IsEqualTo(26d).Within(1e-12);
        var expectedSetbackX = Math.Sqrt(9.5 * 9.5 - 36);
        await Assert.That(firstContact.X).IsEqualTo(expectedSetbackX).Within(1e-12);
        await Assert.That(otherContact.X).IsEqualTo(-expectedSetbackX).Within(1e-12);

        foreach (var section in new[] { split.FloorToSeam, split.SeamToWall, split.OtherEnd })
        {
            var clock = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
            await Assert.That(clock.HasSameBounds(section.BlendTrim.DomainStart, section.BlendTrim.DomainEnd)).IsTrue();
            await Assert.That(clock.HasSameBounds(section.CylinderTrim.DomainStart, section.CylinderTrim.DomainEnd)).IsTrue();
            var onBlend = CurveGapQueries.TryBoundLiftGapInDomain(section.Curve, section.BlendTrim, split.Blend,
                split.Blend.ActiveSurfaceBounds, clock, Tolerance / 2, default, out var blendGap,
                allowPolynomialTaylor: true, usePolynomialPieces: true);
            var onCylinder = CurveGapQueries.TryBoundLiftGapInDomain(section.Curve, section.CylinderTrim, cylinder.Surface,
                cylinderDomain, clock, Tolerance / 2, default, out var cylinderGap, allowPolynomialTaylor: true, usePolynomialPieces: true);
            await Assert.That(onBlend && blendGap <= Tolerance / 2).IsTrue();
            await Assert.That(onCylinder && cylinderGap <= Tolerance / 2).IsTrue();
            var overlap = source.ClassifyFaceCurve(split.Cylinder,
                new CurveOnSurface(cylinder.Surface, section.CylinderTrim, cylinderDomain), Tolerance).Intervals.ToArray();
            await Assert.That(overlap.Length > 0 && overlap.All(part => part.Midpoint.Classification.Location == BrepFacePointLocation.Outside))
                .IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(120d, 1d)]
    [Arguments(35.13, 10d)]
    public async Task Should_require_a_real_seam_crossing_within_the_original_rim(double degrees, double size)
    {
        var (source, input, guide) = Stock(degrees, 1);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var chamfer in new[] { false, true })
        {
            await Assert.That(ExactRoundBuilder.TryPrepareCrossedCylinderNotchBlend(source, guide, size, chamfer, Tolerance,
                default, out var geometry)).IsFalse();
            await Assert.That(geometry).IsNull();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static (Brep Source, BrepRecord Input, BrepEdgeId Guide) Stock(double degrees, double sign)
    {
        var seam = sign * degrees * Math.PI / 180;
        var path = new CircularArc3d(new Circle3d(Frame3d.Identity, 9.5), seam, seam + Math.Tau);
        var cylinder = BrepPrimitives.CreateExtrusion([path], new(0, 0, 1), 30);
        var notch = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-10, sign > 0 ? 5 : -13, 26)), 20, 8, 6);
        var input = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cylinder), BrepConverter.ToRecordWithRadialUses(notch),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original notch must subtract normally.");
        BrepConverter.ValidateRecord(input);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var guide = source.ClosestEdgeTo(new(0, sign * 5, 26))?.Edge ??
            throw new InvalidOperationException("The original concave notch guide must be selectable.");
        return (source, input, guide);
    }
}
