// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryBlendRunOutTests
{
    /// <summary>Cuts the selected convex edge through the pinned cylindrical end and returns the new face.</summary>
    [Test]
    [Arguments(BrepBlendRunOutKind.Chamfer, 39.03791472296987, 1.0)]
    [Arguments(BrepBlendRunOutKind.Round, 16.714055107294, .5857864376269049)]
    public async Task Should_carry_the_blend_through_a_convex_cylindrical_end(BrepBlendRunOutKind kind, double removedVolume,
        double contactInset)
    {
        var station = Math.Sqrt(375) / 2;
        var body = CreateBar();
        var guide = ReadGuide(body, new(station, -5, 10));
        var source = BrepConverter.ToRecordWithRadialUses(body);

        var success = BrepOperations.TryBlendRunOut(source, [guide], kind, [2], out var completed, out var newFaces);

        await Assert.That(success).IsTrue();
        await Assert.That(completed).IsNotNull();
        await Assert.That(newFaces.Length).IsEqualTo(1);
        var result = BrepConverter.ToKernel(completed!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(body.GetVolume(1e-7) - result.GetVolume(1e-7)).IsEqualTo(removedVolume).Within(1e-5);
        var output = result.GetFace(newFaces[0]);
        await Assert.That(output.Surface.IsPlanar()).IsEqualTo(kind == BrepBlendRunOutKind.Chamfer);

        var faceWitness = new Point3d(station, -5 + contactInset, 10 - contactInset);
        var face = result.ClassifyPoint(faceWitness).Boundary?.Face;
        await Assert.That(face.HasValue).IsTrue();
        await Assert.That(face.GetValueOrDefault()).IsEqualTo(newFaces[0]);
        var cylindricalEnd = result.ClassifyPoint(new(20, 0, 5)).Boundary?.Face;
        await Assert.That(cylindricalEnd.HasValue).IsTrue();
        var ribs = result.GetFaceEdgeIds(newFaces[0]).Intersect(result.GetFaceEdgeIds(cylindricalEnd.GetValueOrDefault())).ToArray();
        await Assert.That(ribs.Length).IsEqualTo(1);
        var rib = result.GetEdge(ribs[0]);
        var middle = rib.Curve.Evaluate(rib.Interval.Midpoint);
        await Assert.That(Math.Sqrt(middle.X * middle.X + middle.Y * middle.Y)).IsEqualTo(20).Within(body.Tolerance);

        var inside = new Point3d(station, -5 + contactInset / 2, 10 - contactInset / 2);
        var original = body.ClassifyPoint(inside, tolerance: body.Tolerance, bodyTolerance: body.Tolerance);
        await Assert.That(original.Region.HasValue).IsTrue();
        await Assert.That(body.GetRegion(original.Region.GetValueOrDefault()).IsVoid).IsFalse();
        var zone = result.Tolerance;
        var removed = result.ClassifyPoint(inside, tolerance: zone, bodyTolerance: zone);
        await Assert.That(removed.Region.HasValue).IsTrue();
        await Assert.That(result.GetRegion(removed.Region.GetValueOrDefault()).IsVoid).IsTrue();
        var retained = result.ClassifyPoint(new(station, 0, 5));
        await Assert.That(retained.Region.HasValue).IsTrue();
        await Assert.That(result.GetRegion(retained.Region.GetValueOrDefault()).IsVoid).IsFalse();
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length)).IsEqualTo((6, 12, 8));
    }

    /// <summary>Fills a concave cove edge through the prism clipped from the pinned SolidCore stock.</summary>
    [Test]
    [Arguments(BrepBlendRunOutKind.Chamfer, 2d, 36.48670990922586)]
    [Arguments(BrepBlendRunOutKind.Round, 3d, 4.995662412588948)]
    public async Task Should_fill_one_concave_guide_over_the_clipped_backing(BrepBlendRunOutKind kind, double size, double gain)
    {
        const string fixture = "22821-round-concave-edge-ends-on-split-cove.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        // The pinned round and chamfer cases share this exact b11 stock.
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b11"));
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var guide = ReadGuide(stock, new(10, 7.906404023916752, 29));
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((16, 38, 24));
        await Assert.That(stock.TryPlanBlendRunOut([guide], kind, [size], out var plans)).IsTrue();
        var plan = plans.Single();
        await Assert.That(plan.IsConcave).IsTrue();

        var success = BrepOperations.TryBlendRunOut(source, [guide], kind, [size], out var completed, out var faces);

        await Assert.That(success).IsTrue();
        await Assert.That(completed).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(1);
        var result = BrepConverter.ToKernel(completed!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-9) - stock.GetVolume(1e-9)).IsEqualTo(gain).Within(1e-5);
        var before = stock.ClassifyPoint(plan.Inside, tolerance: stock.Tolerance, bodyTolerance: stock.Tolerance);
        var after = result.ClassifyPoint(plan.Inside, tolerance: result.Tolerance, bodyTolerance: result.Tolerance);
        await Assert.That(before.Region is { } air && stock.GetRegion(air).IsVoid).IsTrue();
        await Assert.That(after.Region is { } material && !result.GetRegion(material).IsVoid).IsTrue();
        var passingFaces = Enumerable.Range(0, result.Faces.Length).Select(index => new BrepFaceId(index)).Where(face =>
            result.TryGetFaceParametersAtPoint(face, plan.FacePoint, plan.Tolerance, out _));
        await Assert.That(passingFaces.SequenceEqual(faces)).IsTrue();
        await Assert.That(result.GetFace(faces[0]).Surface.IsPlanar()).IsEqualTo(kind == BrepBlendRunOutKind.Chamfer);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Applies both convex blends through the cylindrical end in either guide order.</summary>
    [Test]
    [Arguments(BrepBlendRunOutKind.Chamfer, 1.5, 60.95719442677931, false)]
    [Arguments(BrepBlendRunOutKind.Chamfer, 1.5, 60.95719442677931, true)]
    [Arguments(BrepBlendRunOutKind.Round, 2.0, 33.42811021458715, false)]
    [Arguments(BrepBlendRunOutKind.Round, 2.0, 33.42811021458715, true)]
    public async Task Should_cut_two_convex_blends_in_either_order(BrepBlendRunOutKind kind, double rearSize,
        double removedVolume, bool reverse)
    {
        const double frontSize = 2;
        var station = Math.Sqrt(375) / 2;
        var body = CreateBar();
        var front = ReadGuide(body, new(station, -5, 10));
        var rear = ReadGuide(body, new(station, 5, 10));
        var source = BrepConverter.ToRecordWithRadialUses(body);
        BrepEdgeId[] guides = reverse ? [rear, front] : [front, rear];
        double[] sizes = reverse ? [rearSize, frontSize] : [frontSize, rearSize];
        int[] sides = reverse ? [1, -1] : [-1, 1];

        await Assert.That(body.TryPlanBlendRunOut(guides, kind, sizes, out var plans)).IsTrue();
        await Assert.That(plans.Select(plan => plan.Edge).SequenceEqual(guides) && plans.All(plan => !plan.IsConcave)).IsTrue();

        var success = BrepOperations.TryBlendRunOut(source, guides, kind, sizes, out var completed, out var newFaces);

        await Assert.That(success).IsTrue();
        await Assert.That(completed).IsNotNull();
        await Assert.That(newFaces.Length).IsEqualTo(2);
        await Assert.That(newFaces[0].Index < newFaces[1].Index).IsTrue();
        var result = BrepConverter.ToKernel(completed!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((8, 18, 12));
        // The two section integrals measure material from X = 0 to X = sqrt(400 - Y²).
        await Assert.That(body.GetVolume(1e-7) - result.GetVolume(1e-7)).IsEqualTo(removedVolume)
            .Within(kind == BrepBlendRunOutKind.Chamfer ? 1e-5 : 2e-5);

        var zone = result.Tolerance;
        var cylindricalEnd = result.ClassifyPoint(new(20, 0, 5), tolerance: zone, bodyTolerance: zone).Boundary?.Face;
        await Assert.That(cylindricalEnd.HasValue).IsTrue();
        var cylindricalEdges = result.GetFaceEdgeIds(cylindricalEnd.GetValueOrDefault());
        var witnessed = new HashSet<BrepFaceId>();
        for (var i = 0; i < guides.Length; i++)
        {
            var inset = sizes[i] * (kind == BrepBlendRunOutKind.Chamfer ? .5 : 1 - 1 / Math.Sqrt(2));
            var faceWitness = new Point3d(station, sides[i] * (5 - inset), 10 - inset);
            var matching = newFaces.Where(face =>
                result.TryGetFaceParametersAtPoint(face, faceWitness, plans[i].Tolerance, out _)).ToArray();
            await Assert.That(matching.Length).IsEqualTo(1);
            var face = matching[0];
            await Assert.That(witnessed.Add(face)).IsTrue();
            await Assert.That(result.GetFace(face).Surface.IsPlanar()).IsEqualTo(kind == BrepBlendRunOutKind.Chamfer);

            var ribs = result.GetFaceEdgeIds(face).Intersect(cylindricalEdges).ToArray();
            await Assert.That(ribs.Length).IsEqualTo(1);
            var rib = result.GetEdge(ribs[0]);
            var middle = rib.Curve.Evaluate(rib.Interval.Midpoint);
            await Assert.That(Math.Sqrt(middle.X * middle.X + middle.Y * middle.Y)).IsEqualTo(20).Within(zone);

            var inside = new Point3d(station, sides[i] * (5 - inset / 2), 10 - inset / 2);
            var removed = result.ClassifyPoint(inside, tolerance: zone, bodyTolerance: zone);
            await Assert.That(removed.Region.HasValue).IsTrue();
            await Assert.That(result.GetRegion(removed.Region.GetValueOrDefault()).IsVoid).IsTrue();
        }
        var retained = result.ClassifyPoint(new(station, 0, 5), tolerance: zone, bodyTolerance: zone);
        await Assert.That(retained.Region.HasValue).IsTrue();
        await Assert.That(result.GetRegion(retained.Region.GetValueOrDefault()).IsVoid).IsFalse();
    }

    /// <summary>Refuses an edge with flat ends before constructing or publishing any run-out.</summary>
    [Test]
    public async Task Should_refuse_a_flat_ended_guide()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var guide = ReadGuide(body, new(5, 0, 10));
        var source = BrepConverter.ToRecordWithRadialUses(body);

        var success = BrepOperations.TryBlendRunOut(source, [guide], BrepBlendRunOutKind.Chamfer, [2],
            out var completed, out var newFaces);

        await Assert.That(success).IsFalse();
        await Assert.That(completed).IsNull();
        await Assert.That(newFaces.IsEmpty).IsTrue();
    }

    /// <summary>Refuses an interfering selection without publishing either individually feasible chamfer.</summary>
    [Test]
    public async Task Should_refuse_overlapping_convex_guides_together()
    {
        var body = CreateBar();
        var station = Math.Sqrt(375) / 2;
        var first = ReadGuide(body, new(station, -5, 10));
        var second = ReadGuide(body, new(station, 5, 10));
        var source = BrepConverter.ToRecordWithRadialUses(body);
        await Assert.That(body.TryPlanBlendRunOut([first], BrepBlendRunOutKind.Chamfer, [4.75], out _)).IsTrue();
        await Assert.That(body.TryPlanBlendRunOut([second], BrepBlendRunOutKind.Chamfer, [5.25], out _)).IsTrue();

        var success = BrepOperations.TryBlendRunOut(source, [first, second], BrepBlendRunOutKind.Chamfer, [4.75, 5.25],
            out var completed, out var newFaces);

        await Assert.That(success).IsFalse();
        await Assert.That(completed).IsNull();
        await Assert.That(newFaces.IsEmpty).IsTrue();
    }

    /// <summary>Refuses disjoint stock regions even when the selected curved-end guide admits a plan.</summary>
    [Test]
    public async Task Should_refuse_a_source_with_two_material_regions()
    {
        var bar = CreateBar();
        var other = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, 30, 0)), 10, 10, 10);
        var assembly = BrepStitcher.Gather([bar, other]);
        var source = BrepConverter.ToRecordWithRadialUses(assembly);
        var guide = ReadGuide(assembly, new(Math.Sqrt(375) / 2, -5, 10));
        await Assert.That(assembly.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(assembly.TryPlanBlendRunOut([guide], BrepBlendRunOutKind.Chamfer, [2], out _)).IsTrue();

        var success = BrepOperations.TryBlendRunOut(source, [guide], BrepBlendRunOutKind.Chamfer, [2],
            out var completed, out var newFaces);

        await Assert.That(success).IsFalse();
        await Assert.That(completed).IsNull();
        await Assert.That(newFaces.IsEmpty).IsTrue();
    }

    private static Brep CreateBar()
    {
        // Pinned fork_4a58f3d_round_ending_on_a_cylinder.rs, represented as the same extruded section.
        var end = Math.Sqrt(375);
        var angle = Math.Asin(.25);
        var circle = new Circle3d(Frame3d.Identity, 20);
        return BrepPrimitives.CreateLinearSweep([
            Line(new(0, -5, 0), new(end, -5, 0)),
            new CircularArc3d(circle, -angle, angle).ToBSplineCurve(),
            Line(new(end, 5, 0), new(0, 5, 0)),
            Line(new(0, 5, 0), new(0, -5, 0)),
        ], new(0, 0, 1), 10);

        static BSplineCurve Line(Point3d start, Point3d finish) => new LineSegment3d(start, finish).ToBSplineCurve();
    }

    private static BrepEdgeId ReadGuide(Brep body, Point3d midpoint) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
    {
        var edge = body.GetEdge(new(i));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length < 1e-8;
    }));
}
