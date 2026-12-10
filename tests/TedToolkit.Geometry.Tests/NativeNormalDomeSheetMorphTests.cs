// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Replays the flat-sheet case of deform/brep.rs::dome_control_surface_shapes_box_and_sheet.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class NativeNormalDomeSheetMorphTests
{
    /// <summary>Morphs the source plane onto the native dome using its regular target normals and retained UV clock.</summary>
    [Test]
    public async Task Should_morph_the_flat_sheet_when_normal_to_normal_has_zero_height()
    {
        const double tolerance = .01;
        var unit = new Bounds2d(0, 0, 1, 1);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var flat = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var dome = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, 5, 0), new(0, 10, 0),
             new(5, 0, 0), new(5, 5, 12), new(5, 10, 0),
             new(10, 0, 0), new(10, 5, 0), new(10, 10, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var map = new SurfaceMorphMap(plane, new(0, 0, 10, 10), dome, unit,
            new(OffsetMode: SurfaceMorphOffsetMode.NormalToNormal));
        var stock = BrepPrimitives.CreateSurfaceSheet(flat, tolerance: 1e-6);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        await Assert.That(BrepOperations.TryMorph(input, map, tolerance, out var moved)).IsTrue();
        var record = moved ?? throw new InvalidOperationException("The flat sheet must follow the normal-to-normal dome map.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(JsonSerializer.Serialize(record.Loops)).IsEqualTo(JsonSerializer.Serialize(input.Loops));
        await Assert.That(JsonSerializer.Serialize(record.Vertices)).IsEqualTo(JsonSerializer.Serialize(input.Vertices));

        var surface = body.GetFace(new(0)).Surface;
        await Assert.That(surface.ActiveSurfaceBounds).IsEqualTo(unit);
        await Assert.That(surface.Evaluate(.5, .5)).IsEqualTo(new Point3d(5, 5, 3));
        var (point, u, v) = surface.EvaluateWithDerivatives(.25, .5);
        await Assert.That(point).IsEqualTo(new Point3d(2.5, 5, 2.25));
        var normal = u.Cross(v);
        await Assert.That(normal.Z).IsGreaterThan(0);
        await Assert.That(normal.X / normal.Z).IsEqualTo(-.6).Within(1e-12);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-8, out var lift)).IsTrue();
            await Assert.That(lift).IsLessThanOrEqualTo(1e-8);
        }
    }
}
