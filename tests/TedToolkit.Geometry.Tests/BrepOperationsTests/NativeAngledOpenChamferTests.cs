// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::chamfers_by_sides_take_the_face_asked and the planar angle-limit control.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeAngledOpenChamferTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(false, false)]
    [Arguments(true, true)]
    [Arguments(false, true)]
    public async Task Should_build_the_original_box_chamfer_using_a_distance_and_an_angle_from_the_chosen_support(bool topFirst, bool unequal)
    {
        var (input, source, edge, top, front) = ReadBox();
        var snapshot = JsonSerializer.Serialize(input);
        var angle = unequal ? Math.Atan(.5) : Math.PI / 4;
        var size = ChamferSize.FromDistanceAndAngle(2, angle);
        var first = topFirst ? top : front;
        var facing = topFirst ? new Vector3d(0, 0, 1) : new(0, -1, 0);
        if (!source.TryPrepareChamfer(edge, first, size, out var preparation) || preparation.Definition is not AngledChamfer definition)
            throw new InvalidOperationException("The measured original wedge must supply its distance and angle.");
        var secondDistance = unequal ? 1d : 2d;
        var setbacks = definition.GetSetbacks();
        await Assert.That(setbacks.First).IsEqualTo(2d);
        await Assert.That(setbacks.Second).IsEqualTo(secondDistance).Within(1e-14);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, edge, first, size, out var kernel, out var kernelFace)).IsTrue();
        if (kernel is null)
            throw new InvalidOperationException("The original solid must accept its prepared angled section.");
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(edge, first, size), out var named, out var namedFace))
            .IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, new BrepChamferRequest(edge, first, size), out var detailed,
            out var detailedFace, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, facing, size, out var faced, out var facedId)).IsTrue();
        await Assert.That(namedFace).IsEqualTo(kernelFace);
        await Assert.That(detailedFace).IsEqualTo(kernelFace);
        await Assert.That(facedId).IsEqualTo(kernelFace);
        await Assert.That(facedId).IsEqualTo(new BrepFaceId(source.Faces.Length));
        var expected = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel));
        await Assert.That(JsonSerializer.Serialize(named)).IsEqualTo(expected);
        await Assert.That(JsonSerializer.Serialize(detailed)).IsEqualTo(expected);
        await Assert.That(JsonSerializer.Serialize(faced)).IsEqualTo(expected);

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(faced)) ??
            throw new InvalidOperationException("The angled bevel must survive strict portable exchange.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(6000 - 30 * secondDistance).Within(1e-8);
        var section = body.GetFaceEdgeIds(facedId);
        var topRail = body.GetEdge(section.Intersect(body.GetFaceEdgeIds(top)).Single());
        var frontRail = body.GetEdge(section.Intersect(body.GetFaceEdgeIds(front)).Single());
        await Assert.That(20 - topRail.Curve.Evaluate(topRail.Interval.Midpoint).Y)
            .IsEqualTo(20 - (topFirst ? 2 : secondDistance)).Within(1e-12);
        await Assert.That(frontRail.Curve.Evaluate(frontRail.Interval.Midpoint).Z)
            .IsEqualTo(10 - (topFirst ? secondDistance : 2)).Within(1e-12);
        foreach (var id in section)
            await Assert.That(body.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
        await Assert.That(portable.Edges.Take(input.Edges.Length).Select(item => item.IsRayTraversalReversed)
            .SequenceEqual(input.Edges.Select(item => item.IsRayTraversalReversed))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(Math.PI / 2)]
    [Arguments(3 * Math.PI / 4)]
    public async Task Should_refuse_the_native_planar_angle_at_or_past_the_opposite_support(double angle)
    {
        var (input, source, edge, top, _) = ReadBox();
        var snapshot = JsonSerializer.Serialize(input);
        var size = ChamferSize.FromDistanceAndAngle(2, angle);
        await Assert.That(source.TryPrepareChamfer(edge, top, size, out _, out var limit)).IsFalse();
        if (limit is not { } reason)
            throw new InvalidOperationException("The measured wedge must supply its original angle limit.");
        await Assert.That(reason).IsEqualTo(new BrepChamferAngleTooLargeRefusal(edge, top, angle, Math.PI / 2));
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, edge, top, size, out var kernel, out _)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, edge, top, size, out var measured,
            out var missingFace, out var kernelRefusal)).IsFalse();
        await Assert.That(measured).IsNull();
        await Assert.That(missingFace).IsEqualTo(default(BrepFaceId));
        await Assert.That(kernelRefusal.HasValue && kernelRefusal.Value == reason).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(edge, top, size), out var named, out _)).IsFalse();
        await Assert.That(named).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, new BrepChamferRequest(edge, top, size), out var detailed,
            out var unbuiltFace, out var portableRefusal)).IsFalse();
        await Assert.That(detailed).IsNull();
        await Assert.That(unbuiltFace).IsEqualTo(default(BrepFaceId));
        await Assert.That(portableRefusal.HasValue && portableRefusal.Value == reason).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, edge, new(0, 0, 1), size, out var faced, out _)).IsFalse();
        await Assert.That(faced).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_omit_the_angle_bound_for_a_nonincident_support_or_an_open_sheet()
    {
        var (box, stock, edge, top, front) = ReadBox();
        var other = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).First(id => id != top && id != front);
        var size = ChamferSize.FromDistanceAndAngle(2, 3 * Math.PI / 4);
        await Check(box, stock, edge, other);

        var open = BrepPrimitives.CreateLinearSweep([
            new LineSegment3d(new(0, 80, 0), new(0, 0, 0)).ToBSplineCurve(),
            new LineSegment3d(new(0, 0, 0), new(80, 0, 0)).ToBSplineCurve(),
        ], new(0, 0, 1), 10, capEnds: false);
        var sheet = BrepConverter.ToRecordWithRadialUses(open);
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(sheet, validateTopology: true);
        var guide = source.ClosestEdgeTo(new(0, 0, 5))?.Edge ?? throw new InvalidOperationException("The open ruling must be selectable.");
        var support = source.GetRadialEdgeUses(guide)[0].Face;
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, guide, support, ChamferSize.FromSetbacks(2, 2), out _, out _)).IsTrue();
        await Check(sheet, source, guide, support);

        async Task Check(BrepRecord record, Brep sourceBody, BrepEdgeId selected, BrepFaceId namedSupport)
        {
            var snapshot = JsonSerializer.Serialize(record);
            await Assert.That(sourceBody.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(sourceBody, selected, namedSupport, size,
                out var kernel, out _, out var kernelRefusal)).IsFalse();
            await Assert.That(kernel).IsNull();
            await Assert.That(kernelRefusal).IsNull();
            await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(record, new BrepChamferRequest(selected, namedSupport, size),
                out var body, out _, out var refusal)).IsFalse();
            await Assert.That(body).IsNull();
            await Assert.That(refusal).IsNull();
            await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
        }
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Edge, BrepFaceId Top, BrepFaceId Front) ReadBox()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, 10);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(input, validateTopology: true);
        var edge = body.ClosestEdgeTo(new(15, 0, 10))?.Edge ?? throw new InvalidOperationException("The original top front guide must be selectable.");
        if (!body.TryGetChamferSupports(edge, out var supports))
            throw new InvalidOperationException("Expected the native top and front supports.");
        return supports.FirstOutwardNormal.Z == 1 ? (input, body, edge, supports.First, supports.Second) :
            (input, body, edge, supports.Second, supports.First);
    }
}
