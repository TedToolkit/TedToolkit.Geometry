// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the actual shaft and first R3 geometry in SolidCore #21938.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenShaftFlatEndGeometryTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_both_original_bottom_sections_of_the_r3_conic_round(bool oppositeSeam)
    {
        var (body, selected) = ReadSource(oppositeSeam);
        var original = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((4, 6, 4, 4));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(2291.305695872479).Within(1e-7);
        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(body, selected, 3, Tolerance, out var geometry)).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The original two-support R3 branch must reach both true floor cuts.");
        await Assert.That(geometry.Guides.Contains(selected)).IsTrue();
        await Assert.That(geometry.Guides.Length).IsEqualTo(oppositeSeam ? 1 : 2);
        await Assert.That(geometry.First.Rim == geometry.Last.Rim).IsEqualTo(!oppositeSeam);
        await Assert.That(geometry.Round.Definition.Class).IsEqualTo(ExactRoundClass.Conic);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(geometry.Round.Definition, geometry.Round.Surface)).IsTrue();
        var face = body.GetFace(geometry.Bottom);
        var held = body.GetEdge(geometry.Chord);
        var overlap = Math.Min(geometry.First.ChordRemainder.Max, geometry.Last.ChordRemainder.Max) -
                      Math.Max(geometry.First.ChordRemainder.Min, geometry.Last.ChordRemainder.Min);
        await Assert.That(overlap).IsGreaterThan(0);
        await Assert.That(overlap).IsLessThan(held.Interval.Length);
        await CheckSection(geometry.First, -1);
        await CheckSection(geometry.Last, 1);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(original);

        async Task CheckSection(ExactRoundBuilder.OpenShaftFlatEndSection section, int side)
        {
            var rib = section.Trace.Curve;
            var cylinder = rib.Evaluate(rib.DomainStart);
            var wall = rib.Evaluate(rib.DomainEnd, SplineKnotSide.Left);
            await Assert.That(cylinder.X).IsEqualTo(-.07370679388964).Within(Tolerance);
            await Assert.That(cylinder.Y).IsEqualTo(side * 4.999456701336106).Within(Tolerance);
            await Assert.That(wall.X).IsEqualTo(3d).Within(Tolerance);
            await Assert.That(wall.Y).IsEqualTo(side * 1.9997868900524955).Within(Tolerance);
            await Assert.That(Math.Abs(cylinder.Z) + Math.Abs(wall.Z)).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(section.RoundLiftBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(section.BottomLiftBound).IsLessThanOrEqualTo(Tolerance);
            var rim = body.GetEdge(section.Rim);
            await Assert.That(section.RimRemainder.IsContainedBy(rim.Interval)).IsTrue();
            await Assert.That(section.RimRemainder.Length).IsLessThan(rim.Interval.Length);
            var rimEnd = rim.StartVertex == section.OriginalCorner ? section.RimRemainder.Min : section.RimRemainder.Max;
            var chordEnd = held.StartVertex == section.OriginalCorner ? section.ChordRemainder.Min : section.ChordRemainder.Max;
            await Assert.That(rim.Curve.Evaluate(rimEnd).OffsetFrom(cylinder).Length).IsLessThan(Tolerance / 64);
            await Assert.That(held.Curve.Evaluate(chordEnd).OffsetFrom(wall).Length).IsLessThan(Tolerance / 64);
            var start = section.Trace.FirstTrim.Evaluate(rib.DomainStart);
            var end = section.Trace.FirstTrim.Evaluate(rib.DomainEnd, SplineKnotSide.Left);
            await Assert.That(Math.Abs(start.X - end.X)).IsGreaterThan(.1);
            foreach (var t in new[] { .125, .5, .875 })
            {
                var p = rib.Evaluate(t);
                var uv = section.Trace.SecondTrim.Evaluate(t);
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(Tolerance);
            }
        }
    }

    [Test]
    [Arguments(4d)]
    [Arguments(5.05)]
    public async Task Should_keep_the_native_stock_when_the_radius_misses_the_original_bottom_rim(double radius)
    {
        var (body, guide) = ReadSource(oppositeSeam: false);
        var original = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(body, guide, radius, Tolerance, out var geometry)).IsFalse();
        await Assert.That(geometry).IsNull();
        var chord = body.ClosestEdgeTo(new Point3d(3, 0, 0));
        if (chord is not { Edge: { } wrong, Distance: < 1e-8 })
            throw new InvalidOperationException("The original bottom chord must remain available as a wrong-owner control.");
        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(body, wrong, 3, Tolerance, out var wrongGeometry)).IsFalse();
        await Assert.That(wrongGeometry).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(original);
    }

    private static (Brep Body, BrepEdgeId Guide) ReadSource(bool oppositeSeam)
    {
        var angle = 8 * Math.PI / 180;
        var (sin, cos) = Math.SinCos(angle);
        if (!Frame3d.TryCreateOrthonormal(new(3 - 20 * sin, -20, -20 * cos), new(cos, 0, -sin), new(0, 1, 0), out var cutFrame))
            throw new InvalidOperationException("The original rotated cutter frame must be regular.");
        var shaftFrame = Frame3d.Identity;
        if (oppositeSeam && !Frame3d.TryCreateOrthonormal(default, new(-1, 0, 0), new(0, -1, 0), out shaftFrame))
            throw new InvalidOperationException("The independent opposite-seam control must be regular.");
        var shaft = BrepPrimitives.CreateCylinder(shaftFrame, 5, 30);
        var cutter = BrepPrimitives.CreateBox(cutFrame, 20, 40, 80);
        var carved = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(shaft), BrepConverter.ToRecordWithRadialUses(cutter),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original cut shaft must exist.");
        var read = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(carved)) ??
            throw new InvalidOperationException("The ordinary shaft record must read back.");
        BrepConverter.ValidateRecord(read);
        var body = BrepConverter.ToKernel(read, validateTopology: true);
        var x = 5 * Math.Cos(Math.PI / 6);
        if (body.ClosestEdgeTo(new Point3d(x, 2.5, (x - 3) / Math.Tan(angle))) is not { Edge: { } guide, Distance: < 1e-8 })
            throw new InvalidOperationException("The native point must pick the actual oblique cylinder/wall section.");
        return (body, guide);
    }
}
