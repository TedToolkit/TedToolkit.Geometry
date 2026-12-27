// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/curve/from_parameters.rs::uv_trim_on_edge and the natural
// rectangle gate in solidcore/topology/face/p1.rs::trim_boundary_rectangle.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LiteralTrimControlNetParityTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_convert_a_whole_analytic_box_with_an_exact_affine_homogeneous_trim(string kind)
    {
        var source = kind switch
        {
            "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8),
            "cone" => BrepPrimitives.CreateCone(Frame3d.Identity, 5, 0, 8),
            "sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 5),
            "torus" => BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 3),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var portable = BrepConverter.ToRecordWithRadialUses(source);
        var old = source.GetLoop(source.GetFace(Face).Loops[0]).GetTrim(3);
        var start = old.ParameterCurve.Evaluate(old.ParameterCurve.DomainStart);
        var end = old.ParameterCurve.Evaluate(old.ParameterCurve.DomainEnd);
        // A common scale in homogeneous UV leaves the entire affine map
        // unchanged, including the native clock of the reversed seam.
        var record = WithTrim(portable, new(1,
            [new(new(2 * start.X, 2 * start.Y), 2), new(new(2 * end.X, 2 * end.Y), 2)],
            [old.ParameterCurve.DomainStart, old.ParameterCurve.DomainStart, old.ParameterCurve.DomainEnd, old.ParameterCurve.DomainEnd]));
        var expected = source.GetFaceControlSurface(Face);
        var quota = expected.ControlPoints.Length;
        var display = BrepOperations.ReadFaceControlNet(record, Face, quota);
        await Assert.That(display.Kind).IsEqualTo(kind);
        await Assert.That(display.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
        var tight = BrepOperations.ReadFaceControlNet(record, Face, quota - 1, true);
        await Assert.That(tight.Refusal == FaceControlNetRefusal.TooLarge).IsTrue();
        await Assert.That(tight.PointCount).IsEqualTo(quota);
        var edit = BrepOperations.ReadFaceControlNet(record, Face, quota, true);
        await Assert.That(edit.Refusal).IsNull();
        await Assert.That(edit.EditRefusal).IsNull();
        await Assert.That(edit.SameSense).IsNull();
        await Assert.That(edit.Rational).IsTrue();
        var net = edit.Surface ?? throw new InvalidOperationException("Missing exact analytic net.");
        await Assert.That(net.Controls.SequenceEqual(BrepOperations.GetFaceControlSurface(record, Face).Controls)).IsTrue();
        await Assert.That(net.Weights.SequenceEqual(expected.Weights.ToArray())).IsTrue();
        await Assert.That(net.KnotsU.SequenceEqual(expected.KnotsU.ToArray())).IsTrue();
        await Assert.That(net.KnotsV.SequenceEqual(expected.KnotsV.ToArray())).IsTrue();
        await Assert.That(edit.Ties.Length).IsEqualTo(expected.GetTiedControlPoints(source.Tolerance).Length);
        var field = BrepOperations.CreateFaceOffsetField(record, Face, [new(new(1, 1), new(0, 0, .25))]);
        await Assert.That(field.IsOnNet(expected)).IsTrue();
    }

    [Test]
    public async Task Should_read_only_the_reversed_seams_active_window_and_retain_its_support_and_carrier_clock()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8);
        var record = BrepConverter.ToRecordWithRadialUses(cylinder);
        // V=8t over the seam's clock [0,1]. At the support endpoints
        // -.5 and 1.5 the line is *outside* the wall in both directions.
        var support = new HomogeneousSplineCurve2dRecord(1,
            [new(new(0, -12), 3), new(new(0, 36), 3)], [-.5, -.5, 1.5, 1.5]);
        var authored = WithTrim(record, support, new(0, 1));
        authored.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(authored);
        var seam = source.GetLoop(source.GetFace(Face).Loops[0]).GetTrim(3);
        await Assert.That(seam.IsReversed).IsTrue();
        await Assert.That(seam.ParameterCurve.DomainStart).IsEqualTo(0d);
        await Assert.That(seam.ParameterCurve.DomainEnd).IsEqualTo(1d);
        await Assert.That(seam.ParameterCurve.Evaluate(.25).Y).IsEqualTo(2d).Within(1e-12);
        var field = BrepOperations.CreateFaceOffsetField(authored, Face, []);
        await Assert.That(field.IsZero).IsTrue();
        var form = source.GetFaceControlSurface(Face);
        await Assert.That(form.ControlPoints.SequenceEqual(cylinder.GetFaceControlSurface(Face).ControlPoints)).IsTrue();
        var read = BrepOperations.ReadFaceControlNet(authored, Face, 18, true);
        await Assert.That(read.Refusal).IsNull();
        var original = BrepConverter.ToRecord(source).Loops[record.Faces[0].Loops[0]].Trims[3];
        await Assert.That(original.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new(0, 1));
        await Assert.That(original.IsReversed).IsTrue();
        var literal = (HomogeneousSplineCurve2dRecord)original.ParameterCurve;
        await Assert.That(literal.Controls.SequenceEqual(support.Controls)).IsTrue();
        await Assert.That(literal.Knots.SequenceEqual(support.Knots)).IsTrue();
        await Assert.That(source.GetLoop(source.GetFace(Face).Loops[0]).GetTrim(3).ParameterCurve)
            .IsSameReferenceAs(seam.ParameterCurve);
    }

    [Test]
    public async Task Should_keep_a_literal_rational_trim_on_an_authored_spline_classified_as_trimmed()
    {
        var sphere = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSphere(Frame3d.Identity, 5));
        var spline = sphere with { Faces = [sphere.Faces[0] with { SurfaceLabel = null }] };
        var face = spline.Faces[0].Surface ?? throw new InvalidOperationException("Missing spline.");
        var v0 = face.KnotsV[face.DegreeV];
        var v1 = face.KnotsV[face.KnotsV.Length - face.DegreeV - 1];
        var record = WithTrim(spline, new(1, [new(new(0, 4 * v0), 4), new(new(0, 4 * v1), 4)], [0, 0, 1, 1]));
        var read = BrepOperations.ReadFaceControlNet(record, Face, 45);
        await Assert.That(read.Refusal).IsNull();
        await Assert.That(read.Trimmed).IsTrue();
        await Assert.That(read.EditRefusal == FaceControlNetEditRefusal.Trimmed).IsTrue();
        await Assert.That(read.SameSense.HasValue).IsTrue();
        await Assert.That(() => BrepOperations.GetFaceControlSurface(record, Face)).Throws<NotSupportedException>();
        var requested = BrepOperations.ReadFaceControlNet(record, Face, 45, true);
        await Assert.That(requested.Trimmed).IsTrue();
        await Assert.That(requested.SameSense).IsEqualTo(read.SameSense);
    }

    [Test]
    public async Task Should_refuse_an_unequal_denominator_a_collapsed_weight_or_a_trim_off_the_side()
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8));
        foreach (var end in new HomogeneousCoordinate2[]
        {
            new(new(0, 16), 2), // Same endpoints, but V=16t/(1+t) disagrees with the edge clock.
            new(new(0, 8), 0),
            new(new(1e-10, 8), 1),
            new(new(0, 7), 1),
        })
        {
            var record = WithTrim(source, new(1, [new(default, 1), end], [0, 0, 1, 1]));
            var edit = BrepOperations.ReadFaceControlNet(record, Face, 18, true);
            await Assert.That(edit.Refusal == FaceControlNetRefusal.NotSpline).IsTrue();
            await Assert.That(edit.Surface).IsNull();
            await Assert.That(() => BrepOperations.CreateFaceOffsetField(record, Face, [])).Throws<NotSupportedException>();
        }
    }

    private static BrepRecord WithTrim(BrepRecord record, HomogeneousSplineCurve2dRecord support, TrimIntervalRecord? interval = null)
    {
        var index = record.Faces[0].Loops.Single();
        var loop = record.Loops[index];
        var trim = loop.Trims[3] with { ParameterCurve = support, ParameterInterval = interval };
        return record with { Loops = record.Loops.SetItem(index, loop with { Trims = loop.Trims.SetItem(3, trim) }) };
    }
}
