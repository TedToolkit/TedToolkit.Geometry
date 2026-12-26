// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs.rs::a_face_net_reads_trimmed_faces_and_refuses_by_kind_and_size
// and tests/analytic_cv_edit.rs::a_spheres_net_is_its_exact_rational_form_with_its_poles_and_seam_tied.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceControlNetReadParityTests
{
    private static readonly BrepFaceId First = new(0);

    [Test]
    public async Task Should_return_the_whole_authored_net_before_testing_whether_it_can_be_edited()
    {
        var support = Patch();
        var whole = BrepPrimitives.CreateSurfaceSheet(support);
        var read = whole.ReadFaceControlNet(First, 8);
        await Assert.That(read.Refusal).IsNull();
        await Assert.That(read.Kind).IsEqualTo("spline");
        await Assert.That(read.PointCount).IsEqualTo(8);
        await Assert.That(read.Clamped).IsEqualTo(SurfaceSeamDirections.Both);
        await Assert.That(read.Periodic).IsEqualTo(SurfaceSeamDirections.None);
        await Assert.That(read.EditRefusal).IsNull();
        await Assert.That(read.SameSense == true).IsTrue();
        await Assert.That(read.Rational).IsFalse();
        await Assert.That(read.Ties.Length).IsEqualTo(0);
        await Assert.That(ReferenceEquals(read.Surface, support)).IsTrue();
        var reverse = BrepStitcher.FlipFaces(whole, [First]).ReadFaceControlNet(First, 8);
        await Assert.That(reverse.SameSense == false).IsTrue();

        var crop = BrepPrimitives.CreateSurfaceSheet(support, new(0, 0, .5, 1));
        var trimmed = crop.ReadFaceControlNet(First, 8, convertToFreeform: true);
        await Assert.That(trimmed.Trimmed).IsTrue();
        await Assert.That(trimmed.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(ReferenceEquals(trimmed.Surface, support)).IsTrue();
        await Assert.That(trimmed.SameSense == true).IsTrue();
        await Assert.That(() => crop.GetFaceControlSurface(First)).Throws<NotSupportedException>();

        var portable = BrepOperations.ReadFaceControlNet(BrepConverter.ToRecordWithRadialUses(crop), First, 8);
        await Assert.That(portable.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        var net = portable.Surface ?? throw new InvalidOperationException("Missing support net.");
        await Assert.That(net.Controls.Length).IsEqualTo(8);
        await Assert.That(net.KnotsU.SequenceEqual(support.KnotsU.ToArray())).IsTrue();
        await Assert.That(net.Controls[^1].X).IsEqualTo(3d);
    }

    [Test]
    public async Task Should_apply_the_point_budget_before_editability_and_report_the_bad_face_first()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(Patch(), new(0, 0, .5, 1));
        var limited = body.ReadFaceControlNet(First, 7, convertToFreeform: true);
        await Assert.That(limited.Refusal == FaceControlNetRefusal.TooLarge).IsTrue();
        await Assert.That(limited.PointCount).IsEqualTo(8);
        await Assert.That(limited.MaxPoints).IsEqualTo(7);
        await Assert.That(limited.Surface).IsNull();
        await Assert.That(limited.Ties.Length).IsEqualTo(0);
        var missing = body.ReadFaceControlNet(new(1), 0);
        await Assert.That(missing.Refusal == FaceControlNetRefusal.NoFace).IsTrue();
        await Assert.That(missing.Face.Index).IsEqualTo(1);
        await Assert.That(missing.FaceCount).IsEqualTo(1);
        await Assert.That(() => body.ReadFaceControlNet(First, -1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_require_explicit_conversion_for_a_sphere_and_preserve_the_authored_support()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 5);
        var display = sphere.ReadFaceControlNet(First, 0);
        await Assert.That(display.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        await Assert.That(display.Kind).IsEqualTo("sphere");
        var over = sphere.ReadFaceControlNet(First, 44, convertToFreeform: true);
        await Assert.That(over.Refusal == FaceControlNetRefusal.TooLarge).IsTrue();
        await Assert.That(over.PointCount).IsEqualTo(45);
        await Assert.That(over.Surface).IsNull();
        var edit = sphere.ReadFaceControlNet(First, 45, convertToFreeform: true);
        var form = edit.Surface ?? throw new InvalidOperationException("Missing sphere control net.");
        await Assert.That(edit.SameSense).IsNull();
        await Assert.That(edit.Rational).IsTrue();
        await Assert.That(edit.EditRefusal).IsNull();
        await Assert.That(form.ControlPointCountU).IsEqualTo(9);
        await Assert.That(form.ControlPointCountV).IsEqualTo(5);
        await Assert.That(form.Weights.Length).IsEqualTo(45);
        await Assert.That(edit.Ties.Count(group => group.Length == 9)).IsEqualTo(2);
        await Assert.That(edit.Ties.Any(group => group.Contains(new(0, 2)) && group.Contains(new(8, 2)))).IsTrue();
        await Assert.That(sphere.GetFace(First).SurfaceLabel is SphereFaceLabel).IsTrue();
        await Assert.That(sphere.ReadFaceControlNet(First, 45).Surface).IsNull();

        var record = BrepConverter.ToRecord(sphere);
        var converted = BrepOperations.ReadFaceControlNet(record, First, 45, convertToFreeform: true);
        await Assert.That(converted.Refusal).IsNull();
        await Assert.That(converted.SameSense).IsNull();
        await Assert.That(converted.Ties.Length).IsEqualTo(edit.Ties.Length);
        var portable = converted.Surface ?? throw new InvalidOperationException("Missing rational net.");
        await Assert.That(portable.Weights.SequenceEqual(form.Weights.ToArray())).IsTrue();
        await Assert.That(BrepOperations.ReadFaceControlNet(record, First, 44, true).Refusal ==
            FaceControlNetRefusal.TooLarge).IsTrue();
    }

    [Test]
    public async Task Should_report_the_original_surface_kind_after_a_refused_conversion()
    {
        var dart = EditableControlSheetTests.Polygon(default, new(4, 0, 0), new(1, .5, 0), new(0, 3, 0));
        var unsupported = dart.ReadFaceControlNet(First, 0, convertToFreeform: true);
        await Assert.That(unsupported.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        await Assert.That(unsupported.Kind).IsEqualTo("plane");

        var plate = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(0, 0, 3, 2));
        await Assert.That(plate.ReadFaceControlNet(First, 4).Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        var converted = plate.ReadFaceControlNet(First, 4, convertToFreeform: true);
        await Assert.That(converted.Refusal).IsNull();
        await Assert.That(converted.PointCount).IsEqualTo(4);
        await Assert.That(converted.SameSense).IsNull();
        await Assert.That(converted.EditRefusal).IsNull();
    }

    [Test]
    public async Task Should_prioritize_trims_before_periodic_and_periodic_before_unclamped_knots()
    {
        var periodic = Patch([-3, -2, -1, 0, 1, 2, 3, 4]);
        var read = BrepPrimitives.CreateSurfaceSheet(periodic).ReadFaceControlNet(First, 8);
        await Assert.That(read.Periodic).IsEqualTo(SurfaceSeamDirections.U);
        await Assert.That(read.Clamped).IsEqualTo(SurfaceSeamDirections.V);
        await Assert.That(read.EditRefusal == FaceControlNetEditRefusal.Periodic).IsTrue();
        var part = BrepPrimitives.CreateSurfaceSheet(periodic, new(0, 0, .5, 1));
        var trim = part.ReadFaceControlNet(First, 8);
        await Assert.That(trim.Periodic).IsEqualTo(SurfaceSeamDirections.U);
        await Assert.That(trim.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        var open = Patch([-4, -2, -1, 0, 1, 2, 3, 4]);
        var loose = BrepPrimitives.CreateSurfaceSheet(open).ReadFaceControlNet(First, 8);
        await Assert.That(loose.Periodic).IsEqualTo(SurfaceSeamDirections.None);
        await Assert.That(loose.EditRefusal == FaceControlNetEditRefusal.Unclamped).IsTrue();
    }

    private static BSplineSurface Patch(double[]? u = null) => BSplineSurface.CreateUnclamped(3, 1,
        [new(0, 0, 0), new(0, 8, 0), new(1, 0, 2), new(1, 8, 1),
         new(2, 0, -1), new(2, 8, 2), new(3, 0, 0), new(3, 8, 1)],
        u ?? [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);
}
