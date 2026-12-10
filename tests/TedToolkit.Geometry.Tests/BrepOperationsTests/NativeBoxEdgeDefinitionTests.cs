// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the R5 exact box edge of issue_2489_blend_faces_are_definitions.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeBoxEdgeDefinitionTests
{
    [Test]
    public async Task Should_retain_the_certified_round_behind_its_analytic_cylinder()
    {
        var (input, result, id) = RoundPinnedEdge();
        var record = result.Faces[id.Index];
        var definition = record.ExactRoundDefinition;
        await Assert.That(record.SurfaceLabel is CylinderSurfaceRecord { Radius: 5 }).IsTrue();
        await Assert.That(definition is
        {
            Class: ExactRoundClassRecord.Line, NetKind: ExactRoundNetKindRecord.Cylinder, Radius: 5,
            SectionOrder: 1, First.Kind: BlendSupportKindRecord.Plane, Second.Kind: BlendSupportKindRecord.Plane,
        }).IsTrue();
        await Assert.That(result.Faces.Count(face => face.ExactRoundDefinition is not null)).IsEqualTo(1);
        await Assert.That(input.Faces.All(face => face.ExactRoundDefinition is null)).IsTrue();
        await Assert.That(BrepOperations.GetExactRoundDefinitions(result)[id.Index]).IsNull();

        result.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(result);
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        var face = restored.GetFace(id);
        var cylinder = (CylinderFaceLabel)face.SurfaceLabel!;
        await Assert.That(ExactRoundBuilder.CertifyCylindricalRoundDefinition(cylinder, face.Surface)).IsTrue();
        var plain = new CylinderFaceLabel(cylinder.Frame, cylinder.Radius);
        await Assert.That(cylinder.Equals(plain) && plain.Equals(cylinder)).IsTrue();
        await Assert.That(cylinder.GetHashCode()).IsEqualTo(plain.GetHashCode());
        var retained = cylinder.RoundDefinition ?? throw new InvalidOperationException("The exact round definition did not round-trip.");
        await Assert.That(retained.ClassificationCenter.OffsetFrom(new(20, 25, 15)).Length).IsLessThan(1e-11);
        var chart = face.Surface.ActiveSurfaceBounds;
        var first = face.Surface.Evaluate(chart.U.Min, chart.V.Min);
        var last = face.Surface.Evaluate(chart.U.Max, chart.V.Min);
        var leader = retained.Leader!;
        await Assert.That(first.OffsetFrom(leader.Evaluate(chart.U.Min)).Length).IsEqualTo(5d).Within(1e-11);
        await Assert.That(last.OffsetFrom(leader.Evaluate(chart.U.Max)).Length).IsEqualTo(5d).Within(1e-11);

        var center = leader.Evaluate(chart.U.Min);
        var next = leader.Evaluate(chart.U.Max);
        var lastRail = face.Surface.Evaluate(chart.U.Min, chart.V.Max);
        var radial = first.OffsetFrom(center);
        var longAxis = lastRail.OffsetFrom(center).Cross(radial);
        if (!Frame3d.TryCreateFromStep(center, longAxis, radial, out var longFrame))
            throw new InvalidOperationException("The complementary cylinder section has no frame.");
        var longer = new CircularArc3d(new(longFrame, 5), 0, 3 * Math.PI / 2).ToBSplineCurve();
        var complement = BSplineSurface.CreateExtrusion(longer, next.OffsetFrom(center), SurfaceParameterAxis.U).Reparameterize(chart);
        await Assert.That(complement.Evaluate(chart.U.Min, chart.V.Min).OffsetFrom(first).Length).IsLessThan(1e-11);
        await Assert.That(complement.Evaluate(chart.U.Min, chart.V.Max).OffsetFrom(lastRail).Length).IsLessThan(1e-11);
        await Assert.That(ExactRoundBuilder.CertifyCylindricalRoundDefinition(cylinder, complement)).IsFalse();

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(restored))).IsEqualTo(json);
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(24000 - 40 * (1 - Math.PI / 4) * 25).Within(1e-6);

        var placed = restored.Translate(new(2, -3, 4));
        var placedRecord = BrepConverter.ToRecordWithRadialUses(placed);
        placedRecord.ValidateTopology(requireMatchingTrimParameters: true);
        var placedBack = BrepConverter.ToKernel(placedRecord, validateTopology: true);
        var placedFace = placedBack.GetFace(id);
        var placedCylinder = (CylinderFaceLabel)placedFace.SurfaceLabel!;
        await Assert.That(ExactRoundBuilder.CertifyCylindricalRoundDefinition(placedCylinder, placedFace.Surface)).IsTrue();
        await Assert.That(placedCylinder.RoundDefinition!.ClassificationCenter.OffsetFrom(new(22, 22, 19)).Length).IsLessThan(1e-11);

        var reflected = restored.Scale(new(-1, 1, 1));
        var reflectedFace = reflected.GetFace(id);
        var reflectedCylinder = (CylinderFaceLabel)reflectedFace.SurfaceLabel!;
        await Assert.That(ExactRoundBuilder.CertifyCylindricalRoundDefinition(reflectedCylinder, reflectedFace.Surface)).IsTrue();
        await Assert.That(reflectedCylinder.RoundDefinition!.ClassificationCenter.OffsetFrom(new(-20, 25, 15)).Length).IsLessThan(1e-11);

        var switched = BrepStitcher.FlipFaces(restored, [id]);
        var switchedRecord = BrepConverter.ToRecordWithRadialUses(switched);
        await Assert.That(switchedRecord.Faces[id.Index].ExactRoundDefinition?.LeaderMap.AlongV == true).IsTrue();
        var switchedFace = BrepConverter.ToKernel(switchedRecord, validateTopology: true).GetFace(id);
        await Assert.That(ExactRoundBuilder.CertifyCylindricalRoundDefinition((CylinderFaceLabel)switchedFace.SurfaceLabel!,
            switchedFace.Surface)).IsTrue();
    }

    [Test]
    public async Task Should_reject_a_round_with_a_tampered_clock_distance_or_rail_support()
    {
        var (_, result, id) = RoundPinnedEdge();
        var face = result.Faces[id.Index];
        var definition = face.ExactRoundDefinition!;
        await Assert.That(() => BrepConverter.ToKernel(Replace(definition with
            { LeaderMap = definition.LeaderMap with { Offset = .125 } }), validateTopology: true)).Throws<ArgumentException>();
        await Assert.That(() => BrepConverter.ToKernel(Replace(definition with
            { First = definition.First with { CenterOffset = definition.First.CenterOffset * .9 } }), validateTopology: true))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepConverter.ToKernel(Replace(definition with
            { First = Rotate(definition.First), Second = Rotate(definition.Second) }), validateTopology: true))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepConverter.ToKernel(Replace(definition with
            { First = Opposite(definition.First) }), validateTopology: true)).Throws<ArgumentException>();

        ExactRoundContactRecord Rotate(ExactRoundContactRecord support)
        {
            // The two rotated planes remain orthogonal and tangent to the same cylinder.
            // They no longer support the transverse endpoints of the stored face.
            var spline = (SplineSurfaceRecord)support.Form;
            var center = definition.ClassificationCenter;
            var factor = Math.Sqrt(.5);
            return support with
            {
                Form = spline with { Controls = [.. spline.Controls.Select(point =>
                    new Coordinate3(point.X, center.Y + factor * ((point.Y - center.Y) - (point.Z - center.Z)),
                        center.Z + factor * ((point.Y - center.Y) + (point.Z - center.Z))))] },
            };
        }

        ExactRoundContactRecord Opposite(ExactRoundContactRecord support)
        {
            // A plane shifted to the opposite side and assigned the opposite signed
            // offset still defines the same cylinder, but touches its other half.
            var spline = (SplineSurfaceRecord)support.Form;
            var point = SurfaceConverter.ToKernel(spline).Evaluate(support.Parameters.X, support.Parameters.Y);
            var center = definition.ClassificationCenter;
            var delta = new Coordinate3(2 * (center.X - point.X), 2 * (center.Y - point.Y), 2 * (center.Z - point.Z));
            return support with
            {
                CenterOffset = -support.CenterOffset,
                Form = spline with { Controls = [.. spline.Controls.Select(control =>
                    new Coordinate3(control.X + delta.X, control.Y + delta.Y, control.Z + delta.Z))] },
            };
        }

        BrepRecord Replace(ExactRoundSurfaceRecord altered) => result with
        {
            Faces = result.Faces.SetItem(id.Index, face with { ExactRoundDefinition = altered }),
        };
    }

    private static (BrepRecord Input, BrepRecord Output, BrepFaceId Face) RoundPinnedEdge()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var edge = new BrepEdgeId(Enumerable.Range(0, stock.Edges.Length).Single(index =>
        {
            var item = stock.GetEdge(new(index));
            return item.Curve.Evaluate(item.Interval.Midpoint) == new Point3d(20, 30, 20);
        }));
        if (!BrepOperations.TryRoundSelectedEdges(input, [new(edge, 5)], out var output, out var faces) || faces is not [var face])
            throw new InvalidOperationException("The pinned single box edge did not return one cylindrical round.");
        return (input, output, face);
    }
}
