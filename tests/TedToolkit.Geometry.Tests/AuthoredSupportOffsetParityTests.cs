// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/field.rs::{field_of_moves,field_face}
// topology/brep/sheet.rs::editable_sheet and surface_cvs.rs::{face_edit_net,face_sheet,untrimmed_face}.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class AuthoredSupportOffsetParityTests
{
    private static readonly BrepFaceId First = new(0);

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_read_the_authored_net_but_refuse_a_trimmed_affine_spline_even_with_conversion(bool triangle)
    {
        var plane = triangle
            ? EditableControlSheetTests.Polygon(default, new(4, 0, 0), new(0, 3, 0))
            : EditableControlSheetTests.Polygon(default, new(4, 0, 0), new(4, 3, 0), new(0, 3, 0));
        var planar = BrepConverter.ToRecordWithRadialUses(plane);
        var face = planar.Faces[0];
        var support = plane.GetFace(First).NurbsForm;
        // Retain the loop, edge clocks, sense and every UV trim. The authored
        // bilinear chart spans [-1,5] x [-1,4] and is exactly the XY plane.
        var authored = face with { Plane = null, Surface = (SplineSurfaceRecord)SurfaceConverter.ToRecord(support) };
        var record = planar with { Faces = planar.Faces.SetItem(0, authored) };
        var body = BrepConverter.ToKernel(record);
        await Assert.That(body.GetFace(First).Plane).IsNull();
        await Assert.That(body.GetLoop(body.GetFace(First).Loops[0]).TrimCount).IsEqualTo(triangle ? 3 : 4);
        var budget = body.ReadFaceControlNet(First, 3, convertToFreeform: true);
        await Assert.That(budget.Refusal == FaceControlNetRefusal.TooLarge).IsTrue();
        await Assert.That(budget.PointCount).IsEqualTo(4);
        var read = body.ReadFaceControlNet(First, 4, convertToFreeform: true);
        await Assert.That(read.Kind).IsEqualTo("spline");
        await Assert.That(read.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(read.SameSense).IsTrue();
        var portable = BrepOperations.ReadFaceControlNet(record, First, 4, convertToFreeform: true);
        await Assert.That(portable.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        var saved = portable.Surface ?? throw new InvalidOperationException("The authored net is missing.");
        await Assert.That(saved.Controls.Length).IsEqualTo(4);
        await Assert.That(saved.Controls[0].X).IsEqualTo(-1d);
        await Assert.That(saved.Controls[^1].X).IsEqualTo(5d);
        await Assert.That(saved.Controls[^1].Y).IsEqualTo(4d);

        var whole = BrepPrimitives.CreateSurfaceSheet(support);
        var field = whole.CreateFaceOffsetField(First, [new(new(1, 1), new(0, 0, .5))]);
        await Assert.That(field.IsOnNet(body.GetFace(First).NurbsForm)).IsTrue();
        await Assert.That(() => body.CreateEditableControlSheet(First)).Throws<NotSupportedException>();
        await Assert.That(() => body.GetFaceControlSurface(First)).Throws<NotSupportedException>();
        await Assert.That(() => body.CreateFaceOffsetField(First, [new(new(1, 1), new(0, 0, .5))])).Throws<NotSupportedException>();
        await Assert.That(() => body.WithFaceOffsetField(First, field)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.CreateEditableControlSheet(record, First)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.GetFaceControlSurface(record, First)).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.CreateFaceOffsetField(record, First, [new(new(1, 1), new(0, 0, .5))]))
            .Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.ApplyFaceOffsetField(record, First, field)).Throws<NotSupportedException>();

        // The same chart is editable over its full rectangle. At the centre
        // the upper-right control contributes a quarter of its displacement.
        var output = BrepOperations.ApplyFaceOffsetField(BrepConverter.ToRecordWithRadialUses(whole), First, field);
        var result = BrepConverter.ToKernel(output);
        await Assert.That(result.GetFaceControlSurface(First).Evaluate(2, 1.5).Z).IsEqualTo(.125).Within(1e-12);
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(whole.GetFaceControlSurface(First).Evaluate(2, 1.5).Z).IsEqualTo(0d);

        // An explicit plane with those very loops is editable on its Coons chart.
        var raw = BrepOperations.ReadFaceControlNet(planar, First, 4);
        await Assert.That(raw.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        var converted = BrepOperations.ReadFaceControlNet(planar, First, 4, convertToFreeform: true);
        await Assert.That(converted.Refusal).IsNull();
        await Assert.That(converted.EditRefusal).IsNull();
        await Assert.That(converted.SameSense).IsNull();
        var coons = BrepConverter.ToKernel(BrepOperations.CreateEditableControlSheet(planar, First));
        await Assert.That(coons.Edges.Length).IsEqualTo(triangle ? 3 : 4);
        var made = BrepOperations.CreateFaceOffsetField(planar, First, [new(new(1, 1), new(0, 0, .5))]);
        await Assert.That(made.IsOnNet(coons.GetSplineSheetControlSurface())).IsTrue();
    }
}
