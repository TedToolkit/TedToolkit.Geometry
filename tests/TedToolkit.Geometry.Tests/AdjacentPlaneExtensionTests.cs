// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the winged arch cases in topology/brep/side_extend.rs and solidcore-ops/tests/extend_dispatch.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class AdjacentPlaneExtensionTests
{
    [Test]
    [Arguments("mixed-arc")]
    [Arguments("mixed-right")]
    [Arguments("mixed-left")]
    [Arguments("mixed-bottom")]
    [Arguments("mixed-taper")]
    [Arguments("mixed-outer")]
    [Arguments("mixed-seam")]
    [Arguments("mixed-tiny")]
    public async Task Should_match_native_continuation_across_a_spline_and_its_adjoining_planes(string key)
    {
        var native = (await SolidCoreReference.ReadObservations("sheet_extension", "TEDTOOLKIT_SHEET_EXTENSION_REFERENCE"))[key];
        var sheet = CreateSheet(key == "mixed-taper");
        var point = key switch
        {
            "mixed-right" => new Point3d(5, -2.5, 10),
            "mixed-left" => new(-5, -2.5, 10),
            "mixed-bottom" => new(0, 5, 0),
            "mixed-taper" => new(2, 6, 10),
            "mixed-outer" => new(5, -5, 5),
            "mixed-seam" => new(5, 0, 5),
            _ => new(0, 5, 10),
        };
        var edge = FindEdge(sheet, point);
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        record = record with
        {
            Faces = [.. record.Faces.Select((face, i) => face with { MassAttribute = new(2 + i, .1) })],
            Edges = [.. record.Edges.Select((item, i) => item with { MassAttribute = new(2 + i, .2) })],
        };
        var distance = key == "mixed-tiny" ? 1e-12 : key == "mixed-bottom" ? 3d : 5d;
        var mode = key switch
        {
            "mixed-left" => CertifiedSurfaceContinuation.Tangent,
            "mixed-bottom" => CertifiedSurfaceContinuation.Curvature,
            _ => CertifiedSurfaceContinuation.Natural,
        };
        if (native[0] == 0)
        {
            await Assert.That(() => BrepOperations.ExtendSheet(record, edge, distance, mode)).Throws<NotSupportedException>();
            return;
        }

        var extension = BrepOperations.ExtendSheet(record, edge, distance, mode);
        if (native[0] == 3)
        {
            await Assert.That(extension.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
            await Assert.That(extension.Body).IsNull();
            return;
        }

        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(extension.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var grown = extension.Body ?? throw new InvalidOperationException("The extension succeeded without a sheet.");
        grown.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(grown, validateTopology: true);
        await Assert.That(result.IsOrientedSheet).IsTrue();
        await Assert.That(grown.Faces.Count(face => face.Plane is not null)).IsEqualTo(2);
        await Assert.That(grown.Edges.Count(item => item.Uses?.Length == 2)).IsEqualTo(2);
        await Assert.That(grown.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(grown.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(grown.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(native[5]).Within(1e-6);

        double[] bounds = [grown.Vertices.Min(v => v.Point.X), grown.Vertices.Min(v => v.Point.Y), grown.Vertices.Min(v => v.Point.Z),
            grown.Vertices.Max(v => v.Point.X), grown.Vertices.Max(v => v.Point.Y), grown.Vertices.Max(v => v.Point.Z)];
        for (var i = 0; i < bounds.Length; i++)
            await Assert.That(bounds[i]).IsEqualTo(native[6 + i]).Within(1e-8);

        if (key == "mixed-taper")
        {
            var step = 5 / Math.Sqrt(105);
            var rightSeam = new Point3d(8 + 3 * step, 0, 10 + 10 * step);
            var leftSeam = new Point3d(-4 + step, 0, 10 + 10 * step);
            await Assert.That(result.Vertices.ToArray().Any(v => v.Point.OffsetFrom(rightSeam).Length < 1e-8)).IsTrue();
            await Assert.That(result.Vertices.ToArray().Any(v => v.Point.OffsetFrom(leftSeam).Length < 1e-8)).IsTrue();

            var source = BrepConverter.ToKernel(record, validateTopology: true);
            var sourceFace = source.GetRadialEdgeUses(edge)[0].Face;
            var mapped = source.ExtendSheetSide(sourceFace, edge, distance, mode);
            var mappedBody = mapped.Body ?? throw new InvalidOperationException("The mapped extension succeeded without a sheet.");
            await Assert.That(mapped.Faces.Length).IsEqualTo(source.Faces.Length);
            foreach (var map in mapped.Faces)
                await Assert.That(mappedBody.GetFace(map.Result).MassAttribute).IsEqualTo(source.GetFace(map.Source).MassAttribute);
            await Assert.That(mapped.Edges.Length).IsEqualTo(source.Edges.Length);
            foreach (var map in mapped.Edges)
            {
                var next = map.Result ?? throw new InvalidOperationException("Every edge has a continuation in the tested arch.");
                await Assert.That(mappedBody.GetEdge(next).MassAttribute).IsEqualTo(source.GetEdge(map.Source).MassAttribute);
                await Assert.That(mappedBody.GetRadialEdgeUses(next).Length).IsEqualTo(source.GetRadialEdgeUses(map.Source).Length);
            }
        }
    }

    private static Brep CreateSheet(bool tapered)
    {
        var (center, radius) = tapered ? (2d, 6d) : (0d, 5d);
        var w = Math.Sqrt(.5);
        var arch = new BSplineSurface(2, 1,
            [new(5, 0, 0), new(center + radius, 0, 10), new(5, 5, 0), new(center + radius, radius, 10),
                new(0, 5, 0), new(center, radius, 10), new(-5, 5, 0), new(center - radius, radius, 10),
                new(-5, 0, 0), new(center - radius, 0, 10)],
            [0, 0, 0, 1, 1, 2, 2, 2], [0, 0, 10, 10], [1, 1, w, w, 1, 1, w, w, 1, 1]);
        var roof = BrepPrimitives.CreateSurfaceSheet(arch);
        var right = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(5, -5, 0), new(0, 5, 0),
            new(center + radius - 5, 0, 10)), new(0, 0, 1, 1));
        var left = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(-5, 0, 0), new(0, -5, 0),
            new(center - radius + 5, 0, 10)), new(0, 0, 1, 1));
        return BrepStitcher.StitchAdvanced([right, roof, left], Brep.DefaultTolerance,
            new(SplitEdgesAtVertices: false)).Body;
    }

    private static BrepEdgeId FindEdge(Brep sheet, Point3d point) => Enumerable.Range(0, sheet.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => sheet.ClosestPointOnEdge(id, point) is { Distance: < 1e-8 });
}
