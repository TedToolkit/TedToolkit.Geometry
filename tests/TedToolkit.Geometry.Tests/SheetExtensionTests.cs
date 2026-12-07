// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the single-face extension paths in solidcore-ops/src/extend.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetExtensionTests
{
    [Test]
    [Arguments("plane")]
    [Arguments("cylinder-height")]
    [Arguments("cylinder-sweep")]
    [Arguments("cylinder-tangent")]
    [Arguments("cylinder-curvature")]
    [Arguments("cylinder-full")]
    [Arguments("cylinder-too-far")]
    [Arguments("sphere-pole")]
    [Arguments("sphere-too-far")]
    [Arguments("spline-natural")]
    [Arguments("spline-tangent")]
    [Arguments("spline-curvature")]
    [Arguments("spline-too-small")]
    public async Task Should_match_the_native_single_face_extension(string key)
    {
        var native = (await SolidCoreReference.ReadObservations("sheet_extension", "TEDTOOLKIT_SHEET_EXTENSION_REFERENCE"))[key];
        var (sheet, pick, distance, mode) = CreateCase(key);
        var edge = FindEdge(sheet, pick);
        var withAttributes = sheet.WithFaceMassAttribute(new(0), new(2, 1)).WithEdgeMassAttribute(edge, new(3, 2));
        var source = BrepConverter.ToRecordWithRadialUses(withAttributes);
        var result = BrepOperations.ExtendSheet(source, edge, distance, mode);

        if (native[0] == 2)
        {
            var status = key == "sphere-too-far" ? CertifiedSurfaceExtensionStatus.PastPole : CertifiedSurfaceExtensionStatus.OverOneTurn;
            await Assert.That(result.Status).IsEqualTo(status);
            await Assert.That(result.WorkableDistance ?? -1).IsEqualTo(native[1]).Within(1e-8);
            await Assert.That(result.Body).IsNull();
            return;
        }
        if (native[0] == 3)
        {
            await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
            await Assert.That(result.Body).IsNull();
            return;
        }

        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var grown = result.Body ?? throw new InvalidOperationException("The extension succeeded without a sheet.");
        grown.ValidateTopology(requireMatchingTrimParameters: true);
        var reconstructed = BrepConverter.ToKernel(grown, validateTopology: true);
        await Assert.That(reconstructed.IsOrientedSheet).IsTrue();
        await Assert.That(grown.Faces[0].MassAttribute).IsEqualTo(source.Faces[0].MassAttribute);
        if (key != "sphere-pole")
            await Assert.That(grown.Edges.Count(e => e.MassAttribute == source.Edges[edge.Index].MassAttribute)).IsEqualTo(1);
        var points = grown.Vertices.Select(p => p.Point).ToArray();
        double[] observation = [1, grown.Vertices.Length, grown.Edges.Length, grown.Faces.Length, grown.Faces[0].Loops.Length,
            reconstructed.GetSurfaceArea(1e-7), points.Min(p => p.X), points.Min(p => p.Y), points.Min(p => p.Z),
            points.Max(p => p.X), points.Max(p => p.Y), points.Max(p => p.Z)];
        for (var i = 0; i < observation.Length; i++)
            await Assert.That(observation[i]).IsEqualTo(native[i]).Within(2e-6);

        if (key is "cylinder-height" or "cylinder-sweep" or "cylinder-full")
            await Assert.That(grown.Faces[0].SurfaceLabel is CylinderSurfaceRecord).IsTrue();
        if (key is "cylinder-tangent" or "cylinder-curvature")
            await Assert.That(grown.Faces[0].SurfaceLabel).IsNull();
        if (key == "cylinder-full")
            await Assert.That(grown.Edges.Count(e => e.Uses?.Length == 2)).IsEqualTo(1);
        if (key == "sphere-pole")
            await Assert.That(grown.Loops[0].Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(1);
    }

    [Test]
    [Arguments("plane-merged-left", 2.5, 0)]
    [Arguments("plane-merged-right", 7.5, 0)]
    [Arguments("plane-merged-seam", 5, 5)]
    public async Task Should_merge_a_planar_sheet_and_map_the_picked_edge(string key, double x, double y)
    {
        var native = (await SolidCoreReference.ReadObservations("sheet_extension", "TEDTOOLKIT_SHEET_EXTENSION_REFERENCE"))[key];
        var arch = BrepConverter.ToKernel(PlanarTrimExtensionTests.ReadSheet("arc"));
        var split = arch.SplitFaceByCurves(new(0), [new LineSegment3d(new(5, 0, 0), new(5, 10, 0))]);
        var sheet = split?.Body ?? throw new InvalidOperationException("The cutter must split the planar arch.");
        var edge = FindEdge(sheet, new(x, y, 0));
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        await Assert.That(record.Faces.Length).IsEqualTo(2);
        if (native[0] == 0)
        {
            await Assert.That(() => BrepOperations.ExtendSheet(record, edge, 5)).Throws<NotSupportedException>();
            return;
        }

        var extended = BrepOperations.ExtendSheet(record, edge, 5);
        var grown = extended.Body ?? throw new InvalidOperationException("The joined planar sheet must extend.");
        await Assert.That(extended.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        grown.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(grown, validateTopology: true);
        await Assert.That(grown.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(grown.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(grown.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(native[5]).Within(1e-6);
        await Assert.That(grown.Vertices.Min(vertex => vertex.Point.Y)).IsEqualTo(native[7]).Within(1e-8);
    }

    [Test]
    public async Task Should_continue_the_named_side_after_axes_are_swapped_and_a_face_is_reversed()
    {
        var form = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(Frame3d.Identity, 10), new(0, 0, Math.PI / 2, 20));
        var sheet = BrepPrimitives.CreateSurfaceSheet(form).ReverseSheetOrientation();
        var source = BrepConverter.ToRecordWithRadialUses(sheet);
        var side = FindEdge(sheet, new(0, 10, 10));
        var extended = BrepOperations.ExtendSheet(source, side, 3).Body!;
        var body = BrepConverter.ToKernel(extended, validateTopology: true);
        var (before, after) = (sheet.GetFace(new(0)), body.GetFace(new(0)));
        await Assert.That(after.FirstSideIsReversed).IsEqualTo(before.FirstSideIsReversed);
        await Assert.That(extended.Vertices.Min(v => v.Point.X)).IsEqualTo(-10 * Math.Sin(.3)).Within(1e-10);
        await Assert.That(BrepOperations.Measure(extended).SurfaceArea).IsEqualTo(100 * Math.PI + 60).Within(1e-6);
    }

    [Test]
    public async Task Should_refuse_a_trimmed_curved_rectangle_inside_a_larger_support()
    {
        var spline = ExtrudedSpline();
        var sheet = BrepPrimitives.CreateSurfaceSheet(spline, new(.2, .1, .8, .9));
        await Assert.That(() => sheet.ExtendSheet(new(0), .4)).Throws<NotSupportedException>();
        await Assert.That(sheet.GetFace(new(0)).NurbsForm).IsEqualTo(spline);
    }

    [Test]
    [Arguments("grid-arch-left", .25)]
    [Arguments("grid-arch-right", .75)]
    [Arguments("grid-inner-seam", .5)]
    [Arguments("grid-rate-left", .25)]
    [Arguments("grid-rate-right", .75)]
    [Arguments("grid-rate-low", .75)]
    [Arguments("grid-rate-tiny", .25)]
    public async Task Should_grow_a_whole_spline_grid_at_the_distance_for_the_selected_cell(string key, double u)
    {
        var native = (await SolidCoreReference.ReadObservations("sheet_extension", "TEDTOOLKIT_SHEET_EXTENSION_REFERENCE"))[key];
        var isArch = key.StartsWith("grid-arch-", StringComparison.Ordinal) || key == "grid-inner-seam";
        var surface = isArch ? ArchSpline() : VariableRateSpline();
        var sheet = BrepPrimitives.CreateSplineSheetGrid(surface, isArch ? [1] : [.5], isArch ? [] : [.5]);
        var at = surface.Evaluate(isArch ? 2 * u : u, key is "grid-rate-low" ? 0 : key is "grid-inner-seam" ? 5 : isArch ? 10 : 1);
        var picked = FindEdge(sheet, at);
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        record = record with
        {
            Faces = [.. record.Faces.Select((f, i) => f with { MassAttribute = new(2 + i, .1) })],
            Edges = [.. record.Edges.Select((e, i) => e with { MassAttribute = new(2 + i, .2) })],
        };
        if (native[0] == 0)
        {
            await Assert.That(() => BrepOperations.ExtendSheet(record, picked, 5)).Throws<NotSupportedException>();
            return;
        }
        var mode = key switch
        {
            "grid-rate-right" => CertifiedSurfaceContinuation.Tangent,
            "grid-rate-low" => CertifiedSurfaceContinuation.Curvature,
            _ => CertifiedSurfaceContinuation.Natural,
        };
        var growth = BrepOperations.ExtendSheet(record, picked, isArch ? 5 : native[0] == 3 ? 1e-12 : 1, mode);
        if (native[0] == 3)
        {
            await Assert.That(growth.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
            await Assert.That(growth.Body).IsNull();
            return;
        }
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(growth.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var grown = growth.Body ?? throw new InvalidOperationException("The extension succeeded without a grid.");
        grown.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(grown, validateTopology: true);
        await Assert.That(result.IsOrientedSheet).IsTrue();
        await Assert.That(grown.Faces.Select(face => face.MassAttribute).SequenceEqual(record.Faces.Select(face => face.MassAttribute))).IsTrue();
        await Assert.That(grown.Edges.Select(e => e.MassAttribute!.Value.Density).Order()
            .SequenceEqual(record.Edges.Select(e => e.MassAttribute!.Value.Density).Order())).IsTrue();
        await Assert.That(grown.Edges.Count(e => e.Uses?.Length == 2)).IsEqualTo(record.Edges.Count(e => e.Uses?.Length == 2));
        await Assert.That(grown.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(grown.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(grown.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(native[5]).Within(2e-6);
        if (isArch)
        {
            var seam = FindEdge(result, new(0, 5, 12.5));
            await Assert.That(result.GetRadialEdgeUses(seam).Length).IsEqualTo(2);
            await Assert.That(grown.Vertices.All(vertex => Math.Abs(vertex.Point.Z) < 1e-8 || Math.Abs(vertex.Point.Z - 15) < 1e-8)).IsTrue();
        }
        else
        {
            var max = 1 + 1 / (2 + 2 * u);
            var min = -1 / (2 + 2 * u);
            await Assert.That(grown.Vertices.Max(vertex => vertex.Point.Y)).IsEqualTo(native[10]).Within(1e-8);
            await Assert.That(grown.Vertices.Min(vertex => vertex.Point.Y)).IsEqualTo(native[7]).Within(1e-8);
            var expected = key == "grid-rate-low" ? min : max;
            var boundary = key == "grid-rate-low" ? result.GetFace(new(0)).Surface.DomainV.Start : result.GetFace(new(1)).Surface.DomainV.End;
            await Assert.That(boundary).IsEqualTo(expected).Within(1e-8);
            await Assert.That(result.GetFace(new(0)).Surface.DomainV.End).IsEqualTo(.5);
        }
    }

    [Test]
    [Arguments(1, 0)]
    [Arguments(5, 1)]
    public async Task Should_integrate_the_thickness_volume_after_extending_a_sphere_to_its_pole(double thickness, int observation)
    {
        var native = (await SolidCoreReference.ReadObservations("sheet_extension", "TEDTOOLKIT_SHEET_EXTENSION_REFERENCE"))["sphere-pole-thickness"];
        var (sheet, pick, distance, mode) = CreateCase("sphere-pole");
        var edge = FindEdge(sheet, pick);
        var record = BrepConverter.ToRecordWithRadialUses(sheet.WithFaceMassAttribute(new(0), new(1, thickness)));
        var grown = BrepOperations.ExtendSheet(record, edge, distance, mode).Body!;
        var measure = BrepOperations.Measure(grown, 1e-7);
        await Assert.That(measure.Volume).IsEqualTo(native[observation]).Within(1e-6);
    }

    private static (Brep Sheet, Point3d Pick, double Distance, CertifiedSurfaceContinuation Mode) CreateCase(string key)
    {
        var mode = key.EndsWith("-tangent", StringComparison.Ordinal) ? CertifiedSurfaceContinuation.Tangent
            : key.EndsWith("-curvature", StringComparison.Ordinal) || key == "plane" ? CertifiedSurfaceContinuation.Curvature
            : CertifiedSurfaceContinuation.Natural;
        if (key == "plane")
            return (BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 9, 8)), new(3, 8, 0), 5, mode);
        if (key.StartsWith("spline-", StringComparison.Ordinal))
            return (BrepPrimitives.CreateSurfaceSheet(ExtrudedSpline()), new(2, 1.5, 1), key == "spline-too-small" ? 1e-12 : .4, mode);
        if (key.StartsWith("sphere-", StringComparison.Ordinal))
        {
            var form = SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(Frame3d.Identity, 2), new(0, -Math.PI / 6, Math.PI / 2, Math.PI / 6));
            var x = Math.Sqrt(1.5);
            return (BrepPrimitives.CreateSurfaceSheet(form), new(x, x, 1), key == "sphere-too-far" ? 3 : 2 * Math.PI / 3, mode);
        }
        var full = key == "cylinder-full";
        var cylinder = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(Frame3d.Identity, 10), new(0, 0, full ? Math.Tau : Math.PI / 2, 20));
        var sheet = BrepPrimitives.CreateSurfaceSheet(cylinder);
        var d = Math.Sqrt(50);
        return key switch
        {
            "cylinder-height" => (sheet, new(d, d, 20), 5, mode),
            "cylinder-full" => (sheet, new(-10, 0, 20), 5, mode),
            "cylinder-too-far" => (sheet, new(0, 10, 10), 51, mode),
            _ => (sheet, new(0, 10, 10), 3, mode),
        };
    }

    private static BSplineSurface ExtrudedSpline() => new(2, 1,
        [new(0, 0, 0), new(0, 3, 0), new(1, 0, 0), new(1, 3, 0), new(2, 0, 1), new(2, 3, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface ArchSpline()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(5, 0, 0), new(5, 0, 10), new(5, 5, 0), new(5, 5, 10), new(0, 5, 0), new(0, 5, 10),
                new(-3, 5, 0), new(-3, 5, 10), new(-3, 2, 0), new(-3, 2, 10)],
            [0, 0, 0, 1, 1, 2, 2, 2], [0, 0, 10, 10], [1, 1, w, w, 1, 1, w, w, 1, 1]);
    }

    private static BSplineSurface VariableRateSpline() => new(2, 1,
        [new(0, 0, 0), new(0, 2, 0), new(2, 0, 0), new(2, 3, 0), new(4, 0, 2), new(4, 4, 2)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    private static BrepEdgeId FindEdge(Brep sheet, Point3d point) => Enumerable.Range(0, sheet.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => sheet.ClosestPointOnEdge(id, point) is { Distance: < 1e-8 });
}
