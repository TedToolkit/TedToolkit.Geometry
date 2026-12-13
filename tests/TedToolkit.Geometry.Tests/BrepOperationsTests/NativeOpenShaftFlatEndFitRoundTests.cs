// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the radius suggested near the interior peak in SolidCore #21938.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenShaftFlatEndFitRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_the_same_cut_shaft_at_the_native_retry_radius(bool oppositeSeam)
    {
        var angle = 8 * Math.PI / 180;
        var (sin, cos) = Math.SinCos(angle);
        if (!Frame3d.TryCreateOrthonormal(new(3 - 20 * sin, -20, -20 * cos), new(cos, 0, -sin), new(0, 1, 0), out var cut))
            throw new InvalidOperationException("The native cutter plane must be regular.");
        var frame = Frame3d.Identity;
        if (oppositeSeam && !Frame3d.TryCreateOrthonormal(default, new(-1, 0, 0), new(0, -1, 0), out frame))
            throw new InvalidOperationException("The opposite seam must keep the same cylinder.");
        var source = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(frame, 5, 30)),
            BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(cut, 20, 40, 80)), BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The native stock must exist through ordinary subtraction.");
        var input = JsonSerializer.Serialize(source);
        var body = ReadStrict(input);
        var x = 5 * Math.Cos(Math.PI / 6);
        if (body.ClosestEdgeTo(new Point3d(x, 2.5, (x - 3) / Math.Tan(angle))) is not { Edge: { } selected, Distance: < Tolerance })
            throw new InvalidOperationException("The source pick must locate the cylinder-to-wall guide.");
        var retry = 8 * cos / (1 + cos) - 1000 * body.GetEdge(selected).Tolerance;

        if (!ExactRoundBuilder.TryInsertOpenRound(body, selected, retry, out var kernel, out var made) ||
            !BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(selected, retry)], out var portable,
                out var faces, out var refusal))
            throw new InvalidOperationException("Both ordinary entries must close on the original stock at the native retry radius.");
        await Assert.That(refusal).IsNull();
        await Assert.That(faces.SequenceEqual([made])).IsTrue();
        await Assert.That(made.Index).IsEqualTo(body.Faces.Length);
        var output = JsonSerializer.Serialize(portable);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(output);
        var final = ReadStrict(output);
        await Assert.That((final.Faces.Length, final.Edges.Length, final.Vertices.Length, final.Loops.Length)).IsEqualTo((5, 9, 6, 5));
        await Assert.That(final.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(final.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(final.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(final.GetFace(made).SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic, Radius: var r } && r == retry)
            .IsTrue();
        var volume = final.GetVolume(1e-9);
        await Assert.That(volume).IsGreaterThan(0);
        await Assert.That(volume).IsLessThan(body.GetVolume(1e-9));

        var cylinderId = body.GetRadialEdgeUses(selected).ToArray().Single(use => body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel).Face;
        var originalCylinder = body.GetFace(cylinderId);
        var cylinderChart = originalCylinder.ModeledDomain ?? originalCylinder.Surface.ActiveSurfaceBounds;
        var railIds = final.GetLoop(final.GetFace(made).Loops[0]).Edges.ToArray().Where(use =>
            final.GetRadialEdgeUses(use.Edge).ToArray().Any(twin => twin.Face == cylinderId)).Select(use => use.Edge).ToArray();
        await Assert.That(railIds.Length).IsEqualTo(oppositeSeam ? 1 : 2);
        if (!oppositeSeam)
        {
            var first = final.GetEdge(railIds[0]);
            var last = final.GetEdge(railIds[1]);
            var station = first.Interval.Max;
            await Assert.That(last.Interval.Min).IsEqualTo(station);
            await Assert.That(first.EndVertex).IsEqualTo(last.StartVertex);
            await Assert.That(final.GetFace(made).Surface.KnotsU.ToArray().Contains(station)).IsTrue();
        }
        foreach (var id in railIds)
        {
            var rail = final.GetEdge(id);
            var owner = final.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == cylinderId);
            var trim = final.GetLoop(final.GetFace(cylinderId).Loops[owner.LoopIndex]).GetTrim(owner.TrimIndex).ParameterCurve
                ?? throw new InvalidOperationException("The original cylinder must carry an authored trim for each new rail.");
            await Assert.That(rail.Interval.HasSameBounds(trim.DomainStart, trim.DomainEnd)).IsTrue();
            await Assert.That(CurveGapQueries.TryBoundLiftGapInDomain(rail.Curve, trim, originalCylinder.Surface, cylinderChart, rail.Interval,
                Tolerance, default, out var bound, allowPolynomialTaylor: true, usePolynomialPieces: true)).IsTrue();
            await Assert.That(bound).IsLessThanOrEqualTo(Tolerance);
        }

        var top = Array.FindIndex(body.Faces.ToArray(), face => face.Surface.ControlPoints.ToArray().All(point => point.Z == 30));
        await Assert.That(top >= 0).IsTrue();
        await Assert.That(JsonSerializer.Serialize(portable.Faces[top])).IsEqualTo(JsonSerializer.Serialize(source.Faces[top]));
        foreach (var loop in source.Faces[top].Loops)
            await Assert.That(JsonSerializer.Serialize(portable.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(source.Loops[loop]));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(input);
    }

    private static Brep ReadStrict(string json)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("The B-rep must read back.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
