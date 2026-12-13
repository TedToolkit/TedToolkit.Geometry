// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the equal-size chain preparation in chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeTangentCuspChamferPreparationTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(0d)]
    [Arguments(20d)]
    public async Task Should_keep_the_planar_anchor_for_both_hands_of_the_tangent_chamfer_chain(double yFace)
    {
        var (record, body) = ReadStock(yFace);
        var snapshot = JsonSerializer.Serialize(record);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var seed = Pick(body, new(16.25, yFace, 17.75));
        var chain = BrepOperations.FindTangentEdgeChain(record, [seed], double.DegreesToRadians(2));
        var members = chain.Members.ToArray();
        var expected = yFace == 0 ? new[] { 13, 16, 19 } : [14, 17, 20];
        await Assert.That(members.Select(id => id.Index).SequenceEqual(expected)).IsTrue();
        await Assert.That(chain.UndecidedEdges.IsEmpty).IsTrue();

        var planar = body.GetEdge(members[0]);
        var ellipse = body.GetEdge(members[1]);
        var joint = new[] { planar.StartVertex, planar.EndVertex }.Intersect([ellipse.StartVertex, ellipse.EndVertex]).Single() ??
            throw new InvalidOperationException("The straight guide and cap arc must share their original tangent vertex.");
        await Assert.That(body.TryGetEdgeTurn(members[0], members[1], joint, out var turn) && turn < 1e-7).IsTrue();
        if (yFace == 20)
            await Assert.That(body.GetEdgeConvexityAtVertex(members[1], joint, Math.PI / 18)).IsNull();
        var rib = body.GetEdge(members[2]);
        var cusp = new[] { rib.StartVertex, rib.EndVertex }.Except([ellipse.StartVertex, ellipse.EndVertex]).Single() ??
            throw new InvalidOperationException("The shared cylindrical rib must keep its separate tangent end.");
        await Assert.That(body.GetEdgeConvexityAtVertex(members[2], cusp, Math.PI / 18)).IsNull();

        var requests = Array.ConvertAll(members, id =>
            new BrepChamferRequest(id, body.GetRadialEdgeUses(id)[0].Face, ChamferSize.FromSetbacks(.4, .4)));
        await CheckOffsets(requests);
        Array.Reverse(requests);
        await CheckOffsets(requests);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(snapshot);
        if (yFace == 20)
        {
            // A tolerantly valid but no longer coincident authored trim must not
            // inherit the sharp sector from interior samples of the same edge.
            var shifted = ShiftMirrorEllipseEnd(record, members[1]);
            var altered = BrepConverter.ToKernel(shifted, validateTopology: true);
            await Assert.That(altered.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(altered.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(altered.TryBoundEdgeTrimGap(members[1], Tolerance, out _)).IsTrue();
            await Assert.That(altered.GetEdgeConvexityAtVertex(members[1], joint, Math.PI / 18)).IsNull();
            await Assert.That(altered.TryPrepareChamfers(requests, out var separatelyPrepared)).IsTrue();
            await Assert.That(separatelyPrepared.Select(item => item.Edge).SequenceEqual(requests.Select(item => item.Edge))).IsTrue();
            var fixedAnchor = separatelyPrepared.Single(result => result.Edge == members[0]);
            var separatedEllipse = separatelyPrepared.Single(result => result.Edge == members[1]);
            await Assert.That(fixedAnchor.FirstNormalOffset).IsEqualTo(.4).Within(1e-12);
            await Assert.That(separatedEllipse.FirstNormalOffset).IsGreaterThan(.5);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(altered)))
                .IsEqualTo(JsonSerializer.Serialize(shifted));
        }

        async Task CheckOffsets(BrepChamferRequest[] ordered)
        {
            await Assert.That(body.TryPrepareChamfers(ordered, out var prepared)).IsTrue();
            await Assert.That(prepared.Select(item => item.Edge).SequenceEqual(ordered.Select(item => item.Edge))).IsTrue();
            foreach (var result in prepared)
            {
                if (result.Definition is not SetbackChamfer definition)
                    throw new InvalidOperationException("Each regular member must have the anchored setback definition.");
                await Assert.That(definition.WedgeAngleRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
                await Assert.That(result.FirstNormalOffset).IsEqualTo(.4).Within(1e-12);
                await Assert.That(result.SecondNormalOffset).IsEqualTo(.4).Within(1e-12);
            }
        }
    }

    private static BrepRecord ShiftMirrorEllipseEnd(BrepRecord record, BrepEdgeId ellipse)
    {
        var uses = record.Edges[ellipse.Index].Uses ??
            throw new InvalidOperationException("The original mirror ellipse must have authored radial uses.");
        var used = uses.Single(use => use.Face == 6);
        var loopId = record.Faces[used.Face].Loops[used.LoopIndex];
        var loop = record.Loops[loopId];
        var trim = loop.Trims[used.TrimIndex];
        if (trim.ParameterCurve is not SplineCurveRecord { Degree: 2 } uv ||
            uv.Controls[^1] is not { X: 1, Y: > .75 and < .751 } || trim.ParameterInterval is not { End: 1 })
            throw new InvalidOperationException("The mirror ellipse must end at the natural clamped boundary of the bevel chart.");
        var endpoint = uv.Controls[^1];
        var shiftedCurve = uv with { Controls = uv.Controls.SetItem(uv.Controls.Length - 1, endpoint with { Y = endpoint.Y + 1e-11 }) };
        var shiftedLoop = loop with { Trims = loop.Trims.SetItem(used.TrimIndex, trim with { ParameterCurve = shiftedCurve }) };
        var shifted = record with { Loops = record.Loops.SetItem(loopId, shiftedLoop) };
        shifted.ValidateTopology(requireMatchingTrimParameters: true);
        return shifted;
    }

    private static (BrepRecord Record, Brep Body) ReadStock(double yFace)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);
        var source = BrepConverter.ToRecordWithRadialUses(box);
        if (!BrepOperations.TryChamferOpenEdge(source, Pick(box, new(20, 10, 20)), 6, out var beveled, out _, out _))
            throw new InvalidOperationException("The ordinary D6 bevel must build.");
        beveled.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(beveled, validateTopology: true);
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, Pick(stock, new(20, yFace, 7)), 1.5, out var first, out _, Tolerance))
            throw new InvalidOperationException("The original R1.5 round must build.");
        var (_, upright) = Exchange(first);
        if (!ExactRoundBuilder.TryInsertOpenRound(upright, Pick(upright, new(20, 10, 14)), 1, out var second, out _, Tolerance))
            throw new InvalidOperationException("The second ordinary round must form the tangent rib.");
        return Exchange(second);
    }

    private static (BrepRecord Record, Brep Body) Exchange(Brep body)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))) ??
            throw new InvalidOperationException("The native chain stock must survive strict record exchange.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, BrepConverter.ToKernel(record, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The original native pick must remain selectable.");
}
