// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers the single-rim conical topology in SolidCore gallery case #11774.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCappedApexWriterTests
{
    /// <summary>Restores the proved pole and radial trim positions on either end of the conical wall.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_round_trip_both_capped_cone_apex_orientations(bool apexAtStart)
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        if (apexAtStart && !Frame3d.TryCreate(new(40, 0, 0), new(0, 0, -1), new(0, -1, 0), out frame))
            throw new InvalidOperationException("The cardinal placement is invalid.");
        var (radius, height) = apexAtStart ? (15d, 40d) : (4d, 20d);
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(frame,
            apexAtStart ? 0 : radius, apexAtStart ? radius : 0, height));
        source.ValidateTopology(requireMatchingTrimParameters: true);

        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var reopened = BrepConverter.FromSolidCoreNative(file);
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        var wallId = new BrepFaceId(Enumerable.Range(0, reopened.Faces.Length)
            .Single(index => reopened.Faces[index].SurfaceLabel is ConeSurfaceRecord));
        var wall = body.GetFace(wallId);
        var rawWall = file.Solid.GetProperty("faces")[wallId.Index];
        var loop = reopened.Loops[reopened.Faces[wallId.Index].Loops[0]];
        var singular = loop.Trims.Single(trim => trim.SingularVertex.HasValue);
        var apex = body.GetVertex(new(singular.SingularVertex!.Value)).Point;
        var station = apexAtStart ? 0 : height;
        var seam = reopened.Edges.Single(edge => edge.StartVertex != edge.EndVertex);
        var rim = reopened.Edges.Single(edge => edge.StartVertex == edge.EndVertex);
        var rawSeam = file.Solid.GetProperty("edges")[reopened.Edges.IndexOf(seam)].GetProperty("uses");

        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 2, 2));
        await Assert.That((body.Shells.Length, body.Regions.Length)).IsEqualTo((2, 2));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(Math.PI * radius * radius * height / 3).Within(2e-7);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(Math.PI * (radius * radius + radius * double.Hypot(radius, height))).Within(2e-7);
        await Assert.That(apex).IsEqualTo(frame.ToWorld(new Point3d(0, 0, station)));
        await Assert.That(wall.Surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, station, out var collapsed) && collapsed).IsTrue();
        await Assert.That(loop.Trims.Length).IsEqualTo(4);
        await Assert.That(rawWall.GetProperty("loops")[0].GetProperty("edges").GetArrayLength()).IsEqualTo(3);
        await Assert.That(rawSeam.GetArrayLength()).IsEqualTo(2);
        await Assert.That(rawSeam[0].GetProperty("upper").GetBoolean()).IsNotEqualTo(rawSeam[1].GetProperty("upper").GetBoolean());
        await Assert.That(rawSeam[0].GetProperty("position").GetInt32()).IsNotEqualTo(rawSeam[1].GetProperty("position").GetInt32());
        await Assert.That((seam.Start, seam.End, rim.Start, rim.End)).IsEqualTo((0d, 1d, 0d, 1d));
        await Assert.That(((CircleRecord)rim.CurveLabel!).Radius).IsEqualTo(radius).Within(1e-12);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(reopened, preserveBoundaries: true).Encode())).IsTrue();
        await CheckTrimLifts(body, apex);
    }

    /// <summary>Refuses a false apex-cone label over the unchanged certified wall.</summary>
    [Test]
    public async Task Should_refuse_a_cone_label_that_puts_the_apex_off_the_collapsed_side()
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(Frame3d.Identity, 4, 0, 20));
        var bad = source with
        {
            Faces = [.. source.Faces.Select(face => face.SurfaceLabel is ConeSurfaceRecord cone
                ? face with { SurfaceLabel = cone with { RadiusAtOrigin = 4.125 } }
                : face)],
        };
        bad.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(bad)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a valid cone whose native rational encoding splits its exact apex row.</summary>
    [Test]
    public async Task Should_refuse_an_apex_that_loses_exact_collapse_in_native_encoding()
    {
        var frame = Frame3d.Identity.Translate(new(7, 2, 3));
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(frame, 4, 0, 20));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var wallIndex = Enumerable.Range(0, source.Faces.Length).Single(index => source.Faces[index].SurfaceLabel is ConeSurfaceRecord);
        var form = source.Faces[wallIndex].Surface!;
        var wall = body.GetFace(new(wallIndex)).Surface;
        var x = form.Controls[3].X;
        var middleWeight = form.Weights[3];
        var storedNumerator = x * middleWeight;

        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wall.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 20, out var collapsed) && collapsed).IsTrue();
        await Assert.That(Enumerable.Range(0, 9).All(column => form.Controls[2 * column + 1].X == 7)).IsTrue();
        await Assert.That(form.Weights[1]).IsEqualTo(1);
        await Assert.That(middleWeight).IsEqualTo(Math.Sqrt(.5));
        await Assert.That(storedNumerator / middleWeight).IsEqualTo(Math.BitDecrement(7));

        await Assert.That(() => BrepConverter.ToSolidCoreNative(source)).Throws<NotSupportedException>()
            .WithMessageMatching("*cannot preserve the exactly collapsed apex*");
    }

    private static async Task CheckTrimLifts(Brep body, Point3d apex)
    {
        var edgeGap = 0d;
        var poleGap = 0d;
        for (var index = 0; index < body.Faces.Length; index++)
        {
            var face = body.GetFace(new(index));
            foreach (var loop in face.Loops.ToArray())
            for (var position = 0; position < body.GetLoop(loop).TrimCount; position++)
            {
                var trim = body.GetLoopTrim(new(new(index), false), loop, position);
                for (var step = 0; step <= 16; step++)
                {
                    var fraction = step / 16d;
                    var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                    var point = face.Plane is { } plane ? plane.Evaluate(uv.X, uv.Y) : face.Surface.Evaluate(uv.X, uv.Y);
                    if (trim.Edge is { } id)
                    {
                        var edge = body.GetEdge(id);
                        edgeGap = Math.Max(edgeGap, point.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction))).Length);
                    }
                    else
                        poleGap = Math.Max(poleGap, point.OffsetFrom(apex).Length);
                }
            }
        }
        await Assert.That(edgeGap).IsLessThanOrEqualTo(1e-10);
        await Assert.That(poleGap).IsLessThanOrEqualTo(1e-10);
    }
}
