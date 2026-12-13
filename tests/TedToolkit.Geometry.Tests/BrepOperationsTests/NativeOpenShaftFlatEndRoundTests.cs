// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the first ordinary R3 round of the cut shaft in SolidCore #21938.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenShaftFlatEndRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_the_native_r3_round_on_both_ends_of_the_original_cut_shaft(bool oppositeSeam)
    {
        var (source, body, id) = ReadSource(oppositeSeam);
        var input = JsonSerializer.Serialize(source);
        await Assert.That(ExactRoundBuilder.TryPrepareOpenShaftFlatEndGeometry(body, id, 3, Tolerance, out var geometry)).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The two original bottom contacts must be prepared.");
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, id, 3, out var kernel, out var made)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(id, 3)], out var portable,
            out var faces, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        if (kernel is null || portable is null)
            throw new InvalidOperationException("Both ordinary entries must close the R3 round.");
        await Assert.That(faces.SequenceEqual([made])).IsTrue();
        await Assert.That(made.Index).IsEqualTo(4);
        await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel)));
        var final = ReadStrict(portable);
        await Assert.That((final.Faces.Length, final.Edges.Length, final.Vertices.Length, final.Loops.Length)).IsEqualTo((5, 9, 6, 5));
        await Assert.That(final.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(final.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(final.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(final.GetVolume(1e-9)).IsLessThan(body.GetVolume(1e-9));
        await Assert.That(IsVoid(body, new(4.998, 0, 14.28))).IsFalse();
        await Assert.That(IsVoid(final, new(4.998, 0, 14.28))).IsTrue();
        await Assert.That(IsVoid(final, new(0, 0, 15))).IsFalse();
        await Assert.That(final.GetFace(made).SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic, Radius: 3 }).IsTrue();

        var top = geometry.Top.Index;
        await Assert.That(JsonSerializer.Serialize(portable.Faces[top])).IsEqualTo(JsonSerializer.Serialize(source.Faces[top]));
        foreach (var loop in source.Faces[top].Loops)
            await Assert.That(JsonSerializer.Serialize(portable.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(source.Loops[loop]));
        await CheckHeld(geometry.Chord, clipped: true);
        await CheckHeld(geometry.First.Rim, clipped: true);
        if (geometry.Last.Rim != geometry.First.Rim)
            await CheckHeld(geometry.Last.Rim, clipped: true);
        await CheckHeld(geometry.Seam, clipped: !oppositeSeam);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(input);

        async Task CheckHeld(BrepEdgeId edge, bool clipped)
        {
            var prior = source.Edges[edge.Index];
            var next = portable.Edges[edge.Index];
            await Assert.That(JsonSerializer.Serialize(next.Curve)).IsEqualTo(JsonSerializer.Serialize(prior.Curve));
            var original = new ParameterInterval(prior.Start, prior.End);
            if (clipped)
            {
                var active = new ParameterInterval(next.Start, next.End);
                await Assert.That(active.IsContainedBy(original)).IsTrue();
                await Assert.That(active.Length).IsLessThan(original.Length);
            }
            else
            {
                await Assert.That(next.Start).IsEqualTo(prior.Start);
                await Assert.That(next.End).IsEqualTo(prior.End);
            }
            if (prior.Uses is not { } priorUses || next.Uses is not { } nextUses)
                throw new InvalidOperationException("Both strict records must expose the original radial identities.");
            foreach (var use in priorUses)
            {
                var match = nextUses.Single(entry => entry.Face == use.Face &&
                    entry.LoopIndex == use.LoopIndex && entry.IsUpper == use.IsUpper);
                var priorTrim = ReadTrim(source, use);
                var nextTrim = ReadTrim(portable, match);
                await Assert.That(JsonSerializer.Serialize(nextTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(priorTrim.ParameterCurve));
                if (clipped)
                    await Assert.That(nextTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(next.Start, next.End));
                else
                    await Assert.That(nextTrim.ParameterInterval == priorTrim.ParameterInterval).IsTrue();
            }
        }
    }

    private static bool? IsVoid(Brep body, Point3d point) =>
        body.ClassifyPoint(point).Region is { } id ? body.GetRegion(id).IsVoid : null;

    private static TrimRecord ReadTrim(BrepRecord body, EdgeUseReferenceRecord use) =>
        body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static (BrepRecord Source, Brep Body, BrepEdgeId Guide) ReadSource(bool oppositeSeam)
    {
        var angle = 8 * Math.PI / 180;
        var (sin, cos) = Math.SinCos(angle);
        if (!Frame3d.TryCreateOrthonormal(new(3 - 20 * sin, -20, -20 * cos), new(cos, 0, -sin), new(0, 1, 0), out var cutFrame))
            throw new InvalidOperationException("The native rotated cutter frame must be regular.");
        var frame = Frame3d.Identity;
        if (oppositeSeam && !Frame3d.TryCreateOrthonormal(default, new(-1, 0, 0), new(0, -1, 0), out frame))
            throw new InvalidOperationException("The opposite-seam control frame must be regular.");
        var shaft = BrepPrimitives.CreateCylinder(frame, 5, 30);
        var cutter = BrepPrimitives.CreateBox(cutFrame, 20, 40, 80);
        var carved = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(shaft), BrepConverter.ToRecordWithRadialUses(cutter),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The native cut shaft must exist.");
        var body = ReadStrict(carved);
        var x = 5 * Math.Cos(Math.PI / 6);
        if (body.ClosestEdgeTo(new Point3d(x, 2.5, (x - 3) / Math.Tan(angle))) is not { Edge: { } guide, Distance: < 1e-8 })
            throw new InvalidOperationException("The native pick must select the beveled cylinder edge.");
        return (carved, body, guide);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        var parsed = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record)) ??
            throw new InvalidOperationException("The round exchange record must read back.");
        BrepConverter.ValidateRecord(parsed);
        return BrepConverter.ToKernel(parsed, validateTopology: true);
    }
}
