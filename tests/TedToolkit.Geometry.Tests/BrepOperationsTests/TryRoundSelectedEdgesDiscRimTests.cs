// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the saved stock and analytic results from SolidCore gallery case #190.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesDiscRimTests
{
    private const double RelativeIntegrationTolerance = 1e-7;

    [Test]
    [Arguments(true, 2d, 994.1518798118414, 1153.3259075937242)]
    [Arguments(true, 2.5d, 957.6922389452784, 1130.454367056383)]
    [Arguments(false, 2d, 994.1518798118414, 1153.3259075937242)]
    [Arguments(false, 2.5d, 957.6922389452784, 1130.454367056383)]
    public async Task Should_consume_the_full_cylindrical_wall_on_either_disk_rim(bool top, double radius, double volume, double area)
    {
        var stock = ReadStock();
        var original = JsonSerializer.Serialize(stock);
        var selected = new BrepEdgeId(top ? 2 : 1);
        var opposite = new BrepEdgeId(top ? 1 : 2);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        if (!BrepOperations.TryRoundSelectedEdges(stock, [new(selected, radius)], out var edited, out var roundFaces))
            throw new InvalidOperationException("The selected rim should consume the cylindrical wall.");
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(edited, validateTopology: true);
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.GetVolume(RelativeIntegrationTolerance)).IsEqualTo(volume)
            .Within(RelativeIntegrationTolerance * volume);
        await Assert.That(body.GetSurfaceArea(RelativeIntegrationTolerance)).IsEqualTo(area)
            .Within(RelativeIntegrationTolerance * area);
        await Assert.That(roundFaces.SequenceEqual([new BrepFaceId(0)])).IsTrue();

        var major = 13 - radius;
        var round = roundFaces.Single();
        var (analyticVolume, analyticArea) = MeasureCappedTorus(body.GetFace(round));
        await Assert.That(analyticVolume).IsEqualTo(volume).Within(1e-8);
        await Assert.That(analyticArea).IsEqualTo(area).Within(1e-8);
        var torus = (TorusSurfaceRecord)edited.Faces[round.Index].SurfaceLabel!;
        await Assert.That((torus.MajorRadius, torus.MinorRadius)).IsEqualTo((major, radius));
        await Assert.That(edited.Faces[round.Index].Surface!.KnotsU.SequenceEqual(stock.Faces[0].Surface!.KnotsU)).IsTrue();
        await Assert.That((torus.Frame.XAxis, torus.Frame.YAxis)).IsEqualTo(
            (((CylinderSurfaceRecord)stock.Faces[0].SurfaceLabel!).Frame.XAxis,
                ((CylinderSurfaceRecord)stock.Faces[0].SurfaceLabel!).Frame.YAxis));
        for (var index = 1; index <= 2; index++)
        {
            await Assert.That(edited.Faces[index].Plane).IsEqualTo(stock.Faces[index].Plane);
            await Assert.That(edited.Faces[index].ModeledDomain).IsEqualTo(stock.Faces[index].ModeledDomain);
        }

        var otherRadius = major + Math.Sqrt(radius * radius - (radius - 2) * (radius - 2));
        await Assert.That(((CircleRecord)edited.Edges[selected.Index].CurveLabel!).Radius).IsEqualTo(major).Within(1e-9);
        await Assert.That(((CircleRecord)edited.Edges[opposite.Index].CurveLabel!).Radius).IsEqualTo(otherRadius).Within(1e-9);
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            var reference = stock.Edges[index];
            var edge = edited.Edges[index];
            await Assert.That((edge.Start, edge.End, edge.StartVertex, edge.EndVertex)).IsEqualTo(
                (reference.Start, reference.End, reference.StartVertex, reference.EndVertex));
            await Assert.That(body.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue().Because($"edge {index}");
        }

        var seamUses = body.GetRadialEdgeUses(new(0)).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses.All(use => use.Face == round) && seamUses[0].IsUpper != seamUses[1].IsUpper).IsTrue();
        await Assert.That(NormalDot(body, selected)).IsEqualTo(1d).Within(1e-8);
        await Assert.That(NormalDot(body, opposite)).IsEqualTo(-(radius - 2) / radius).Within(1e-8);
        if (radius == 2)
        {
            await Assert.That(JsonSerializer.Serialize(edited.Edges[opposite.Index].Curve))
                .IsEqualTo(JsonSerializer.Serialize(stock.Edges[opposite.Index].Curve));
            var cap = (top ? 2 : 1);
            await Assert.That(JsonSerializer.Serialize(edited.Loops[edited.Faces[cap].Loops[0]]))
                .IsEqualTo(JsonSerializer.Serialize(stock.Loops[stock.Faces[cap].Loops[0]]));
        }
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(original);
    }

    [Test]
    public async Task Should_leave_a_smaller_radius_to_the_existing_in_wall_builder_and_refuse_an_axial_pick()
    {
        var stock = ReadStock();
        var tooSmall = Math.BitDecrement(2d);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [new(new(2), tooSmall)], out var unchanged, out var noFaces)).IsFalse();
        await Assert.That(unchanged is null && noFaces.IsEmpty).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [new(new(0), 2.5)], out unchanged, out noFaces)).IsFalse();
        await Assert.That(unchanged is null && noFaces.IsEmpty).IsTrue();

        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 13, 2);
        if (!ExactRoundBuilder.TryInsertCircularRound(cylinder, new(1), .5, out var smaller, out _))
            throw new InvalidOperationException("The existing in-wall operation should retain a cylindrical band.");
        await Assert.That((smaller.Faces.Length, smaller.Edges.Length, smaller.Vertices.Length)).IsEqualTo((4, 5, 3));
        await Assert.That(smaller.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_retain_the_far_rim_at_exact_height_after_an_axis_permutation(int orientation)
    {
        var transform = orientation switch
        {
            0 => new Transform3d(new(4, -3, 7), new(0, 1, 0), new(0, 0, 1)),
            1 => new Transform3d(new(4, -3, 7), new(0, -1, 0), new(0, 0, 1)),
            2 => new Transform3d(new(4, -3, 7), new(0, 0, 1), new(1, 0, 0)),
            _ => new Transform3d(new(4, -3, 7), new(0, 0, -1), new(1, 0, 0)),
        };
        var source = BrepConverter.ToKernel(ReadStock(), validateTopology: true).Transform(transform);
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        if (!BrepOperations.TryRoundSelectedEdges(stock, [new(new(2), 2)], out var edited, out var roundFaces))
            throw new InvalidOperationException("The exact-height round should retain the far rim in this orientation.");
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(edited, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        const double volume = 994.1518798118414;
        await Assert.That(body.GetVolume(RelativeIntegrationTolerance)).IsEqualTo(volume)
            .Within(RelativeIntegrationTolerance * volume);
        var roundId = roundFaces.Single();
        var (analyticVolume, analyticArea) = MeasureCappedTorus(body.GetFace(roundId));
        await Assert.That(analyticVolume).IsEqualTo(volume).Within(1e-8);
        await Assert.That(analyticArea).IsEqualTo(1153.3259075937242).Within(1e-8);
        var round = (TorusSurfaceRecord)edited.Faces[roundId.Index].SurfaceLabel!;
        var wall = (CylinderSurfaceRecord)stock.Faces[0].SurfaceLabel!;
        await Assert.That((round.Frame.XAxis, round.Frame.YAxis)).IsEqualTo((wall.Frame.XAxis, wall.Frame.YAxis));
        await Assert.That(JsonSerializer.Serialize(edited.Edges[1].Curve)).IsEqualTo(JsonSerializer.Serialize(stock.Edges[1].Curve));
        await Assert.That(edited.Faces[2].Plane).IsEqualTo(stock.Faces[2].Plane);
        await Assert.That(body.TryBoundEdgeTrimGap(new(1), 1e-8, out _)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_tilted_far_cap_even_when_the_wall_is_consumed_at_the_axis()
    {
        var stock = ReadStock();
        const double slope = 1e-11;
        var bottom = stock.Faces[2];
        var plane = (PlaneSurfaceRecord)bottom.Plane!;
        var tiltedPlane = plane with
        {
            Origin = plane.Origin with { Z = slope * plane.Origin.X },
            AxisU = plane.AxisU with { Z = slope * plane.AxisU.X },
            AxisV = plane.AxisV with { Z = slope * plane.AxisV.X },
        };
        var tilted = stock with { Faces = stock.Faces.SetItem(2, bottom with { Plane = tiltedPlane }) };
        tilted.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(tilted, validateTopology: true);
        await Assert.That(source.IsManifoldSolid).IsTrue();
        await Assert.That(source.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((3, 3, 2));
        const double nearHeight = 2 + 5e-11;
        var measuredRadius = ((CircleRecord)tilted.Edges[2].CurveLabel!).Radius;
        await Assert.That(2 + measuredRadius * slope).IsGreaterThan(nearHeight);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(tilted, [new(new(2), nearHeight)],
            out var result, out var roundFaces)).IsFalse();
        await Assert.That(result is null && roundFaces.IsEmpty).IsTrue();
    }

    private static (double Volume, double Area) MeasureCappedTorus(BrepFace face)
    {
        var label = (TorusFaceLabel)face.SurfaceLabel!;
        var surface = face.Surface;
        var (u, _) = surface.DomainU;
        var (low, high) = surface.DomainV;
        var (lowerAngle, lowerRadius) = ReadMeridianEnd(low);
        var (upperAngle, upperRadius) = ReadMeridianEnd(high);
        var minor = label.MinorRadius;
        var major = label.MajorRadius;

        // Integrate the solid of revolution between the two actual rim stations.
        // The torus meridian gives radius a + r cos(t) and dz = r cos(t) dt.
        var volume = Math.PI * minor * (VolumePrimitive(upperAngle) - VolumePrimitive(lowerAngle));
        var area = Math.PI * (lowerRadius * lowerRadius + upperRadius * upperRadius) +
            Math.Tau * minor * (major * (upperAngle - lowerAngle) +
                minor * (Math.Sin(upperAngle) - Math.Sin(lowerAngle)));
        return (volume, area);

        double VolumePrimitive(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            return major * major * sin + major * minor * (angle + sin * cos) +
                minor * minor * (sin - sin * sin * sin / 3);
        }

        (double Angle, double Radius) ReadMeridianEnd(double v)
        {
            var point = label.Frame.ToLocal(surface.Evaluate(u, v));
            var radius = double.Hypot(point.X, point.Y);
            return (Math.Atan2(point.Z, radius - label.MajorRadius), radius);
        }
    }

    private static double NormalDot(Brep body, BrepEdgeId edge)
    {
        var uses = body.GetRadialEdgeUses(edge).ToArray();
        var material = body.Shells.ToArray().Single(shell => !body.GetRegion(shell.Region).IsVoid);
        var first = material.Faces.ToArray().Single(side => side.Face == uses[0].Face);
        var second = material.Faces.ToArray().Single(side => side.Face == uses[1].Face);
        return body.TryGetFaceNormalAtEdge(first, edge, out var a) && body.TryGetFaceNormalAtEdge(second, edge, out var b)
            ? a.Normal.Direction.Dot(b.Normal.Direction) : double.NaN;
    }

    private static BrepRecord ReadStock()
    {
        const string name = "190-fillet-rim-as-tall-as-wall.bodies.json.gz";
        const string hash = "883C9020A8497FCDB54E90E045FE319D524AB44CF77EB3632E40EACE95015FA6";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved #190 disk differs from the pinned archive.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b2"));
    }
}
