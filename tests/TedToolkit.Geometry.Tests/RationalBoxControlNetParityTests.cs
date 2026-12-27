// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/topology/face/p1.rs::trim_boundary_rectangle and
// topology/brep/sheet.rs::exact_form_sheet to authored UV carrier clocks.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RationalBoxControlNetParityTests
{
    private static readonly BrepFaceId Wall = new(0);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_a_multi_control_seam_on_its_active_clock_only(bool bounded)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8);
        var original = BrepConverter.ToRecordWithRadialUses(cylinder);
        // Both quadratic numerators equal 8t times their linear denominator.
        // The wider carrier has V=-16 and V=16 at its inactive endpoints.
        // Both cuts are at the midpoint of the remaining knot interval.
        var support = bounded
            ? new HomogeneousSplineCurve2dRecord(2, [new(new(0, -16), 1), new(new(0, -32), 3), new(new(0, 80), 5)],
                [-2, -2, -2, 2, 2, 2])
            : new HomogeneousSplineCurve2dRecord(2, [new(default, 1), new(new(0, 4), 2), new(new(0, 24), 3)],
                [0, 0, 0, 1, 1, 1]);
        var record = WithSeam(original, support, bounded ? new TrimIntervalRecord(0, 1) : null);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(record);
        var boundary = source.GetLoop(source.GetFace(Wall).Loops[0]);
        var authored = boundary.GetTrim(3);
        await Assert.That(authored.IsReversed).IsTrue();
        await Assert.That(authored.ParameterCurve.Evaluate(.25).Y).IsEqualTo(2d).Within(1e-12);
        var sheet = source.CreateEditableControlSheet(Wall);
        var net = sheet.GetSplineSheetControlSurface();
        await Assert.That(net.ControlPoints.SequenceEqual(cylinder.GetFaceControlSurface(Wall).ControlPoints)).IsTrue();
        await Assert.That(BrepOperations.ReadFaceControlNet(record, Wall, 18, true).Refusal).IsNull();
        await Assert.That(BrepOperations.CreateFaceOffsetField(record, Wall, []).IsZero).IsTrue();
        await Assert.That(boundary.GetTrim(3).ParameterCurve).IsSameReferenceAs(authored.ParameterCurve);
        var saved = BrepConverter.ToRecord(source).Loops[record.Faces[0].Loops.Single()].Trims[3];
        await Assert.That(saved.ParameterInterval).IsEqualTo(record.Loops[record.Faces[0].Loops.Single()].Trims[3].ParameterInterval);
        await Assert.That(saved.IsReversed).IsTrue();
        var literal = (HomogeneousSplineCurve2dRecord)saved.ParameterCurve;
        await Assert.That(literal.Controls.SequenceEqual(support.Controls)).IsTrue();
        await Assert.That(literal.Knots.SequenceEqual(support.Knots)).IsTrue();
    }

    [Test]
    public async Task Should_accept_a_nonuniform_clock_only_when_both_seam_uses_follow_the_same_spatial_edge()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8);
        var body = BrepConverter.ToRecordWithRadialUses(cylinder);
        var index = body.Faces[0].Loops.Single();
        var loop = body.Loops[index];
        var seam = loop.Trims[3].Edge ?? throw new InvalidOperationException("Missing cylinder seam.");
        var carrier = body.Edges[seam];
        // The curve is still a generator, but now Z=16t/(1+t). Its two face
        // uses have opposite traversal and the SAME intrinsic edge parameter.
        var edge = carrier with
        {
            Curve = new SplineCurveRecord(1, [new(5, 0, 0), new(5, 0, 8)], [0, 0, 1, 1], [1, 2]),
            CurveLabel = null,
            NativeCarrier = null,
        };
        var source = body with { Edges = body.Edges.SetItem(seam, edge) };
        var left = WithSeam(source, Clock(0));
        var missed = BrepOperations.ReadFaceControlNet(left, Wall, 18, true);
        await Assert.That(missed.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        var opposite = loop.Trims[1];
        var u = cylinder.GetFace(Wall).NurbsForm.DomainU.End;
        var right = opposite with { ParameterCurve = Clock(u) };
        var updated = left.Loops[index] with { Trims = left.Loops[index].Trims.SetItem(1, right) };
        var matched = left with { Loops = body.Loops.SetItem(index, updated) };
        var kept = BrepConverter.ToKernel(matched);
        var loopAfter = kept.GetLoop(kept.GetFace(Wall).Loops[0]);
        await Assert.That(loopAfter.GetTrim(1).ParameterCurve.Evaluate(.5).Y).IsEqualTo(16d / 3).Within(1e-12);
        await Assert.That(kept.GetEdge(new(seam)).Curve.Evaluate(.5).Z).IsEqualTo(16d / 3).Within(1e-12);
        await Assert.That(BrepOperations.ReadFaceControlNet(matched, Wall, 18, true).Refusal).IsNull();
        await Assert.That(kept.GetFaceControlSurface(Wall).ControlPoints.SequenceEqual(
            cylinder.GetFaceControlSurface(Wall).ControlPoints)).IsTrue();

        static HomogeneousSplineCurve2dRecord Clock(double u) =>
            new(1, [new(new(u, 0), 1), new(new(2 * u, 16), 2)], [0, 0, 1, 1]);
    }

    [Test]
    public async Task Should_reject_a_false_box_even_when_the_two_endpoints_and_midpoint_are_correct()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8);
        var original = BrepConverter.ToRecordWithRadialUses(cylinder);
        foreach (var controls in new HomogeneousCoordinate2[][]
        {
            [new(default, 1), new(new(0, 1), 1), new(new(0, 7), 1), new(new(0, 8), 1)], // Retimed inside both halves.
            [new(default, 1), new(new(0, 6), 1), new(new(0, 2), 1), new(new(0, 8), 1)], // Unordered polygon.
            [new(default, 1), new(new(1e-12, 2), 1), new(new(-1e-12, 6), 1), new(new(0, 8), 1)],
            [new(default, 1), new(new(0, 1), 0), new(new(0, 7), 1), new(new(0, 8), 1)],
        })
        {
            var invalid = WithSeam(original, new(3, [.. controls], [0, 0, 0, 0, 1, 1, 1, 1]));
            var read = BrepOperations.ReadFaceControlNet(invalid, Wall, 18, true);
            await Assert.That(read.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
            await Assert.That(() => BrepOperations.GetFaceControlSurface(invalid, Wall)).Throws<NotSupportedException>();
        }
    }

    [Test]
    public async Task Should_leave_the_authored_spline_trim_gate_strict_on_the_same_chart()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8);
        var record = WithSeam(BrepConverter.ToRecordWithRadialUses(cylinder),
            new(2, [new(default, 1), new(new(0, 4), 2), new(new(0, 24), 3)], [0, 0, 0, 1, 1, 1]));
        var authored = record with { Faces = record.Faces.SetItem(0, record.Faces[0] with { SurfaceLabel = null }) };
        var read = BrepOperations.ReadFaceControlNet(authored, Wall, 18, true);
        await Assert.That(read.Trimmed).IsTrue();
        await Assert.That(read.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(() => BrepOperations.CreateFaceOffsetField(authored, Wall, [])).Throws<NotSupportedException>();
    }

    private static BrepRecord WithSeam(BrepRecord body, HomogeneousSplineCurve2dRecord support, TrimIntervalRecord? range = null)
    {
        var index = body.Faces[0].Loops.Single();
        var loop = body.Loops[index];
        var seam = loop.Trims[3] with { ParameterCurve = support, ParameterInterval = range };
        return body with { Loops = body.Loops.SetItem(index, loop with { Trims = loop.Trims.SetItem(3, seam) }) };
    }
}
