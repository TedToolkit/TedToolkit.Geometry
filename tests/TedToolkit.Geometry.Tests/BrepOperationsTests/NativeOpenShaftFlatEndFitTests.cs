// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the source-sized retry near the interior radial peak in SolidCore #21938.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenShaftFlatEndFitTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_native_retry_near_the_interior_rim_peak(bool oppositeSeam)
    {
        var angle = 8 * Math.PI / 180;
        var (sin, cos) = Math.SinCos(angle);
        if (!Frame3d.TryCreateOrthonormal(new(3 - 20 * sin, -20, -20 * cos), new(cos, 0, -sin), new(0, 1, 0), out var cutFrame))
            throw new InvalidOperationException("The native cutter must keep its tilted plane.");
        var cylinderFrame = Frame3d.Identity;
        if (oppositeSeam && !Frame3d.TryCreateOrthonormal(default, new(-1, 0, 0), new(0, -1, 0), out cylinderFrame))
            throw new InvalidOperationException("The opposite seam must keep the same cylinder.");
        var cylinder = BrepPrimitives.CreateCylinder(cylinderFrame, 5, 30);
        var cutter = BrepPrimitives.CreateBox(cutFrame, 20, 40, 80);
        var raw = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cylinder), BrepConverter.ToRecordWithRadialUses(cutter),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original cylinder cut must be available.");
        var saved = JsonSerializer.Serialize(raw);
        var record = JsonSerializer.Deserialize<BrepRecord>(saved) ??
            throw new InvalidOperationException("The cut cylinder must survive strict exchange.");
        BrepConverter.ValidateRecord(record);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        var x = 5 * Math.Cos(Math.PI / 6);
        var pick = new Point3d(x, 2.5, (x - 3) / Math.Tan(angle));
        if (solid.ClosestEdgeTo(pick) is not { Edge: { } guide, Distance: < Tolerance })
            throw new InvalidOperationException("The source point must select the original cylinder to wall edge.");

        var physicalPeak = 8 * cos / (1 + cos);
        var selected = solid.GetEdge(guide);
        var retry = physicalPeak - 1000 * selected.Tolerance;
        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(solid, guide, retry, Tolerance, out var ready)).IsTrue();
        if (ready is null)
            throw new InvalidOperationException("The two certified sections must cover the native retry.");
        await Assert.That(ready.Guides.Length).IsEqualTo(oppositeSeam ? 1 : 2);
        await Assert.That(ready.Round.Definition.Radius).IsEqualTo(retry);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(ready.Round.Definition, ready.Round.Surface)).IsTrue();

        var inner = 5 - retry;
        var cylinderX = 5 * (3 - retry / cos) / inner;
        var cylinderY = Math.Sqrt(25 - cylinderX * cylinderX);
        var wallCenterX = 3 - retry * cos;
        var wallY = Math.Sqrt(inner * inner - wallCenterX * wallCenterX);
        var originalChord = solid.GetEdge(ready.Chord);
        await CheckJoined(ready.First, -1);
        await CheckJoined(ready.Last, 1);

        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(solid, guide, Math.BitIncrement(physicalPeak),
            Tolerance, out var noContact)).IsFalse();
        await Assert.That(noContact).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(solid))).IsEqualTo(saved);

        async Task CheckJoined(ExactRoundBuilder.OpenShaftFlatEndSection section, int sign)
        {
            var trace = section.Trace;
            var rib = trace.Curve;
            await Assert.That(rib.ControlPoints.Length).IsGreaterThan(769);
            await Assert.That(rib.ControlPoints.Length).IsLessThanOrEqualTo(2 * 769 - 1);
            await Assert.That(trace.FirstTrim.Evaluate(.5).Y).IsEqualTo(retry / 2);
            await Assert.That(trace.FirstTrim.Evaluate(.5, SplineKnotSide.Left)).IsEqualTo(trace.FirstTrim.Evaluate(.5));
            await Assert.That(rib.Evaluate(.5, SplineKnotSide.Left)).IsEqualTo(rib.Evaluate(.5));
            await Assert.That(rib.Evaluate(0).OffsetFrom(new(cylinderX, sign * cylinderY, 0)).Length).IsLessThan(Tolerance);
            await Assert.That(rib.Evaluate(1, SplineKnotSide.Left).OffsetFrom(new(3, sign * wallY, 0)).Length).IsLessThan(Tolerance);
            await Assert.That(section.RoundLiftBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(section.BottomLiftBound).IsLessThanOrEqualTo(Tolerance);

            var originalRim = solid.GetEdge(section.Rim);
            var arcClock = originalRim.StartVertex == section.OriginalCorner ? section.RimRemainder.Min : section.RimRemainder.Max;
            var chordClock = originalChord.StartVertex == section.OriginalCorner ? section.ChordRemainder.Min : section.ChordRemainder.Max;
            await Assert.That(originalRim.Curve.Evaluate(arcClock).OffsetFrom(rib.Evaluate(0)).Length).IsLessThan(Tolerance / 64);
            await Assert.That(originalChord.Curve.Evaluate(chordClock).OffsetFrom(rib.Evaluate(1, SplineKnotSide.Left)).Length)
                .IsLessThan(Tolerance / 64);
        }
    }
}
