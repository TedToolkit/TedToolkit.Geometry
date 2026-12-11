// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the circular rows of blend.rs::a_chamfer_angle_past_the_other_face_is_refused_naming_its_bound.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCurvedAngledOpenChamferTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_build_the_named_circular_angle_bevel_below_its_bound(bool frustum)
    {
        var (input, source, guide, first, wall, cap, held, farCap) = Stock(frustum);
        var snapshot = JsonSerializer.Serialize(input);
        var angle = frustum ? Math.PI / 2 : Math.PI / 4;
        var size = ChamferSize.FromDistanceAndAngle(2, angle);
        var request = new BrepChamferRequest(guide, first, size);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, guide, first, size, out var kernel, out var kernelFace)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, guide, first, size, out var measured,
            out var measuredFace, out var kernelRefusal)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, request, out var portable, out var portableFace)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, request, out var detailed,
            out var detailedFace, out var refusal)).IsTrue();
        await Assert.That(kernelRefusal).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That((kernelFace.Index, measuredFace.Index, portableFace.Index, detailedFace.Index)).IsEqualTo((3, 3, 3, 3));

        if (kernel is null || measured is null || portable is null || detailed is null)
            throw new InvalidOperationException("Expected the same complete named circular bevel from all four entry points.");
        var encoded = JsonSerializer.Serialize(portable);
        await Assert.That(JsonSerializer.Serialize(detailed)).IsEqualTo(encoded);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(encoded);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(measured))).IsEqualTo(encoded);
        var record = JsonSerializer.Deserialize<BrepRecord>(encoded) ??
            throw new InvalidOperationException("The circular bevel must survive strict exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo((4, 5, 3, 4));
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(Math.PI * (frustum ? 257d : 5888d / 3)).Within(1e-6);

        var rails = result.GetFaceEdgeIds(portableFace);
        var wallRail = result.GetEdge(rails.Intersect(result.GetFaceEdgeIds(wall)).Single());
        var capRail = result.GetEdge(rails.Intersect(result.GetFaceEdgeIds(cap)).Single());
        foreach (var fraction in new[] { 0d, .21, .5, .76, 1d })
        {
            var a = wallRail.Curve.Evaluate(wallRail.Interval.Evaluate(fraction));
            var b = capRail.Curve.Evaluate(capRail.Interval.Evaluate(fraction));
            await Assert.That(Math.Sqrt(a.X * a.X + a.Y * a.Y)).IsEqualTo(frustum ? 8d : 10d).Within(1e-10);
            await Assert.That(a.Z).IsEqualTo(frustum ? 2d : 18d).Within(1e-10);
            await Assert.That(Math.Sqrt(b.X * b.X + b.Y * b.Y)).IsEqualTo(8d).Within(1e-10);
            await Assert.That(b.Z).IsEqualTo(frustum ? 0d : 20d).Within(1e-10);
        }

        await Assert.That(JsonSerializer.Serialize(record.Faces[farCap.Index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[farCap.Index]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[held.Index])).IsEqualTo(JsonSerializer.Serialize(input.Edges[held.Index]));
        await Assert.That(JsonSerializer.Serialize(record.Loops[record.Faces[farCap.Index].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(input.Loops[input.Faces[farCap.Index].Loops[0]]));
        var heldVertex = input.Edges[held.Index].StartVertex ??
            throw new InvalidOperationException("The far rim must have its original seam vertex.");
        await Assert.That(record.Vertices[heldVertex]).IsEqualTo(input.Vertices[heldVertex]);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false, Math.PI / 2)]
    [Arguments(false, 1.580797063408824)]
    [Arguments(true, 3 * Math.PI / 4)]
    [Arguments(true, 2.5)]
    public async Task Should_report_the_native_circular_angle_bound_on_the_selected_rim(bool frustum, double angle)
    {
        var (input, source, guide, first, _, _, _, _) = Stock(frustum);
        var snapshot = JsonSerializer.Serialize(input);
        var bound = frustum ? 3 * Math.PI / 4 : Math.PI / 2;
        var size = ChamferSize.FromDistanceAndAngle(2, angle);
        var request = new BrepChamferRequest(guide, first, size);
        var expected = new BrepChamferAngleTooLargeRefusal(guide, first, angle, bound);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, guide, first, size, out var kernel,
            out var kernelFace, out var reason)).IsFalse();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, request, out var portable,
            out var portableFace, out var refusal)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(portable).IsNull();
        await Assert.That((kernelFace, portableFace)).IsEqualTo((default(BrepFaceId), default(BrepFaceId)));
        await Assert.That(reason.HasValue && reason.Value == expected).IsTrue();
        await Assert.That(refusal.HasValue && refusal.Value == expected).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(source, guide, first, size, out _, out _)).IsFalse();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, request, out _, out _)).IsFalse();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_report_when_the_cylindrical_angle_sum_rounds_to_its_exclusive_bound()
    {
        var (input, source, guide, first, _, _, _, _) = Stock(frustum: false);
        var snapshot = JsonSerializer.Serialize(input);
        var bound = Math.PI / 2;
        var below = Math.BitDecrement(bound);
        await Assert.That(below).IsLessThan(bound);
        await Assert.That(below + bound).IsEqualTo(Math.PI);
        foreach (var angle in new[] { below, bound, Math.BitIncrement(bound) })
        {
            var size = ChamferSize.FromDistanceAndAngle(2, angle);
            var expected = new BrepChamferAngleTooLargeRefusal(guide, first, angle, bound);
            await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, guide, first, size,
                out var kernel, out _, out var kernelRefusal)).IsFalse();
            await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, new BrepChamferRequest(guide, first, size),
                out var portable, out _, out var refusal)).IsFalse();
            await Assert.That(kernel).IsNull();
            await Assert.That(portable).IsNull();
            await Assert.That(kernelRefusal.HasValue && kernelRefusal.Value == expected).IsTrue();
            await Assert.That(refusal.HasValue && refusal.Value == expected).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_leave_unrelated_and_implicit_rim_requests_unsupported(bool frustum)
    {
        var (input, source, guide, first, _, _, _, farCap) = Stock(frustum);
        var size = ChamferSize.FromDistanceAndAngle(2, 2.5);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(source, guide, farCap, size, out var kernel,
            out _, out var reason)).IsFalse();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(input, new BrepChamferRequest(guide, farCap, size),
            out var portable, out _, out var refusal)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(portable).IsNull();
        await Assert.That(reason).IsNull();
        await Assert.That(refusal).IsNull();

        var fitting = ChamferSize.FromDistanceAndAngle(2, frustum ? Math.PI / 2 : Math.PI / 4);
        await Assert.That(BrepOperations.TryChamferOpenEdgeFacing(input, guide, new(0, 0, -1), fitting, out _, out _)).IsFalse();
        await Assert.That(BrepOperations.TryChamferOpenEdge(input, new BrepChamferRequest(guide, first, ChamferSize.FromSetbacks(2, 2)),
            out _, out _)).IsFalse();
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide, BrepFaceId First, BrepFaceId Wall, BrepFaceId Cap,
        BrepEdgeId Held, BrepFaceId FarCap) Stock(bool frustum)
    {
        var original = frustum ? BrepPrimitives.CreateCone(Frame3d.Identity, 10, 5, 5) : BrepPrimitives.CreateCylinder(Frame3d.Identity, 10, 20);
        var record = BrepConverter.ToRecordWithRadialUses(original);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var guide = body.ClosestEdgeTo(new(0, 10, frustum ? 0 : 20))?.Edge ??
            throw new InvalidOperationException("The pinned circular guide must be selectable.");
        if (!body.TryGetChamferSupports(guide, out var supports))
            throw new InvalidOperationException("The native circular guide must have its two original supports.");
        var first = supports.FirstOutwardNormal.Z < supports.SecondOutwardNormal.Z ? supports.First : supports.Second;
        var wall = body.GetFace(supports.First).SurfaceLabel is CylinderFaceLabel or ConeFaceLabel ? supports.First : supports.Second;
        var cap = wall == supports.First ? supports.Second : supports.First;
        var farCap = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(i => i != wall.Index && i != cap.Index));
        return (record, body, guide, first, wall, cap, body.GetFaceEdgeIds(farCap).Single(), farCap);
    }
}
