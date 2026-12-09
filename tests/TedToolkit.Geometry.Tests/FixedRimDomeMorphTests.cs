// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FixedRimDomeMorphTests
{
    private const double Tolerance = .01;

    [Test]
    public async Task Should_morph_the_native_dome_box_without_moving_its_boundary_edges()
    {
        // SolidCore deform/brep.rs::dome_control_surface_shapes_box_and_sheet uses Translate here.
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 2);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var original = JsonSerializer.Serialize(input);
        var map = CreateDome(rimLift: 0, lateralShift: 0);
        await Assert.That(stock.TryMorphAffine(map, out _)).IsFalse();

        var accepted = BrepOperations.TryMorph(input, map, Tolerance, out var record);
        await Assert.That(accepted).IsTrue();
        var actual = record ?? throw new InvalidOperationException("The fixed-rim dome must produce a solid.");
        actual.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(actual, validateTopology: true);
        var check = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((6, 12, 8));

        var strict = BrepConverter.ToRecordWithRadialUses(result);
        await Assert.That(JsonSerializer.Serialize(strict.Edges)).IsEqualTo(JsonSerializer.Serialize(input.Edges));
        await Assert.That(JsonSerializer.Serialize(strict.Vertices)).IsEqualTo(JsonSerializer.Serialize(input.Vertices));
        await Assert.That(JsonSerializer.Serialize(strict.Loops)).IsEqualTo(JsonSerializer.Serialize(input.Loops));
        for (var i = 0; i < result.Faces.Length; i++)
        {
            BrepFaceId id = new(i);
            var unchangedCenter = Center(stock, id);
            var movedCenter = Center(result, id);
            var cap = unchangedCenter.X == 5 && unchangedCenter.Y == 5;
            if (!cap)
                await Assert.That(JsonSerializer.Serialize(strict.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
            await Assert.That(movedCenter.Z - unchangedCenter.Z).IsEqualTo(cap ? 3 : 0).Within(Tolerance / 4);
        }
        await Assert.That(Region(result, new(5, 5, 1), exterior: true)).IsTrue();
        await Assert.That(Region(result, new(5, 5, 4), exterior: false)).IsTrue();
        await Assert.That(Region(result, new(5, 5, 5.1), exterior: true)).IsTrue();
        var volume = result.GetVolume(1e-7);
        await Assert.That(volume).IsEqualTo(200).Within(1e-3);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
    }

    [Test]
    [Arguments(.125, 0)]
    [Arguments(0, .125)]
    public async Task Should_refuse_a_dome_that_moves_the_rim_or_changes_the_projected_chart(double rimLift, double lateralShift)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 2);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var original = JsonSerializer.Serialize(input);
        var accepted = BrepOperations.TryMorph(input, CreateDome(rimLift, lateralShift), Tolerance, out var result);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
    }

    private static SurfaceMorphMap CreateDome(double rimLift, double lateralShift)
    {
        var basePlane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var target = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, 5, rimLift), new(0, 10, 0),
             new(5, 0, 0), new(5 + lateralShift, 5, 12), new(5, 10, 0),
             new(10, 0, 0), new(10, 5, 0), new(10, 10, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        return new(basePlane, new(0, 0, 10, 10), target, new(0, 0, 1, 1), new(OffsetMode: SurfaceMorphOffsetMode.Translate));
    }

    private static Point3d Center(Brep body, BrepFaceId id)
    {
        var surface = body.GetFace(id).Surface;
        return surface.Evaluate((surface.DomainU.Start + surface.DomainU.End) / 2,
            (surface.DomainV.Start + surface.DomainV.End) / 2);
    }

    private static bool Region(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);
}
