using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetOrientationTests
{
    [Test]
    public async Task Should_turn_the_rectangle_and_restore_its_chart_through_two_turns()
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2);
        var turned = source.ReverseSheetOrientation();
        var originalNormal = Normal(source, new(0), new(0));
        var originalDomain = source.Faces[0].Surface.ActiveSurfaceBounds;
        var reversedDomain = turned.Faces[0].Surface.ActiveSurfaceBounds;
        var reference = await CurvatureSampleReference.Read();
        await SurfaceControlNetEditTests.CheckValues([originalNormal.Dot(Normal(turned, new(0), new(0))),
            BoxDifference(reversedDomain, originalDomain.Transpose()),
            source.Edges.SequenceEqual(turned.Edges) ? 1 : 0, turned.CheckTopology().Length == 0 ? 1 : 0,
            ReadNormal(source, source.Shells[0].Faces[0], new(0)).Dot(ReadNormal(turned, turned.Shells[0].Faces[0], new(0))) < 0 ? 1 : 0],
            reference["sheet-turn-rectangle"], 1e-12);

        var restored = turned.ReverseSheetFaceOrientation(new(0));
        var shellTurned = restored.ReverseShellOrientation(new(0));
        await SurfaceControlNetEditTests.CheckValues([originalNormal.Dot(Normal(restored, new(0), new(0))),
            BoxDifference(originalDomain, restored.Faces[0].Surface.ActiveSurfaceBounds),
            originalNormal.Dot(Normal(shellTurned, new(0), new(0))),
            turned.Shells[0].Faces[0] == shellTurned.Shells[0].Faces[0] ? 1 : 0], reference["sheet-turn-single-and-shell"], 1e-12);
        await Assert.That(restored.IsOrientedSheet).IsTrue();

        var before = BrepConverter.ToRecordWithRadialUses(shellTurned);
        var record = BrepOperations.ReverseSheetOrientation(before);
        var check = BrepConverter.ToKernel(record, validateTopology: true);
        var ordering = check.Edges.SequenceEqual(restored.Edges);
        await SurfaceControlNetEditTests.CheckValues([1, ordering ? 1 : 0, record.Edges.Length], reference["sheet-turn-record"], 0);
    }

    [Test]
    public async Task Should_turn_only_the_selected_face_and_retain_authored_radial_incidence()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 2, 0), new(3, 0, 1), new(3, 2, 1)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var grid = BrepPrimitives.CreateSplineSheetGrid(surface, [.3], [.7]);
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(grid), validateTopology: true);
        var turned = source.ReverseSheetFaceOrientation(new(0));
        await Assert.That(turned.CheckTopology()).IsEmpty();
        await Assert.That(ReferenceEquals(source.Faces[1], turned.Faces[1])).IsTrue();
        var center = source.Faces[0].Surface.ActiveSurfaceBounds.Midpoint;
        var u = center.X;
        var v = center.Y;
        await Assert.That(turned.Faces[0].Surface.Evaluate(v, u).OffsetFrom(source.Faces[0].Surface.Evaluate(u, v)).Length).IsLessThan(1e-12);
        var restored = turned.ReverseSheetFaceOrientation(new(0));
        for (var edge = 0; edge < source.Edges.Length; edge++)
        {
            var uses = turned.GetAuthoredRadialUses(edge);
            await Assert.That(uses).IsNotNull();
            await Assert.That(uses!.Length).IsEqualTo(source.GetRadialEdgeUses(new(edge)).Length);
            foreach (var use in uses)
            {
                var trim = turned.GetLoop(turned.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That(trim.Edge).IsEqualTo(new BrepEdgeId(edge));
                await Assert.That(trim.IsReversed).IsEqualTo(use.IsUpper);
            }
            await Assert.That(restored.GetRadialEdgeUses(new(edge)).SequenceEqual(source.GetRadialEdgeUses(new(edge)))).IsTrue();
        }
    }

    [Test]
    public async Task Should_transpose_the_trim_of_a_circular_sheet_through_the_portable_entry_point()
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var record = BrepConverter.ToRecordWithRadialUses(disk);
        var turned = BrepConverter.ToKernel(BrepOperations.ReverseSheetOrientation(record), validateTopology: true);
        await Assert.That(Normal(disk, new(0), new(0)).Dot(Normal(turned, new(0), new(0)))).IsEqualTo(-1d).Within(1e-12);
        var edge = turned.Edges[0];
        var trim = turned.GetLoop(new(0)).GetTrim(0);
        var largest = 0d;
        for (var i = 0; i <= 20; i++)
        {
            var uv = trim.ParameterCurve.Evaluate(trim.ParameterCurve.DomainStart +
                (trim.ParameterCurve.DomainEnd - trim.ParameterCurve.DomainStart) * i / 20d);
            var point = turned.Faces[0].Surface.Evaluate(uv.X, uv.Y);
            largest = Math.Max(largest, point.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 20d))).Length);
        }
        await Assert.That(largest).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_reverse_the_declared_side_and_mesh_winding_of_a_single_sided_portable_sheet()
    {
        var authored = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2));
        var oneSide = authored with { Shells = [authored.Shells[0] with { Faces = [authored.Shells[0].Faces[0]] }] };
        var source = BrepConverter.ToKernel(oneSide, validateTopology: true);
        var result = BrepOperations.ReverseSheetOrientation(oneSide);
        var turned = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(result.Shells[0].Faces.Length).IsEqualTo(1);
        await Assert.That(turned.Shells[0].Faces.Length).IsEqualTo(2);
        await Assert.That(turned.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var before = ReadNormal(source, source.Shells[0].Faces[0], new(0));
        var after = ReadNormal(turned, turned.Shells[0].Faces[0], new(0));
        await Assert.That(before.Dot(after)).IsEqualTo(-1d).Within(1e-12);
        var beforeMesh = BrepTessellator.TessellateAll(oneSide);
        var afterMesh = BrepTessellator.TessellateAll(result);
        await Assert.That(SignedTwiceArea(beforeMesh)).IsEqualTo(-SignedTwiceArea(afterMesh)).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_closed_shells_even_in_a_body_containing_an_open_sheet()
    {
        var reference = await CurvatureSampleReference.Read();
        var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var expected = BrepConverter.ToRecordWithRadialUses(solid);
        await SurfaceControlNetEditTests.CheckValues(reference["sheet-turn-refusals"], [1, 1, 1, 1], 0);
        await Assert.That(() => solid.ReverseSheetOrientation()).Throws<InvalidOperationException>();
        await Assert.That(() => solid.ReverseShellOrientation(new(0))).Throws<InvalidOperationException>();
        await Assert.That(() => solid.ReverseSheetFaceOrientation(new(0))).Throws<InvalidOperationException>();
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(10, 0, 0)), 3, 2);
        var mixed = BrepStitcher.StitchAdvanced(new[] { sheet, solid }.AsSpan(), 0, new(SplitEdgesAtVertices: false)).Body;
        await Assert.That(() => mixed.ReverseSheetOrientation()).Throws<InvalidOperationException>();
        var after = BrepConverter.ToRecordWithRadialUses(solid);
        await Assert.That(after.Edges.Length).IsEqualTo(expected.Edges.Length);
        await Assert.That(solid.CheckTopology()).IsEmpty();
        await Assert.That(solid.IsManifoldSolid).IsTrue();
    }

    private static Vector3d Normal(Brep body, BrepFaceId face, BrepEdgeId edge)
    {
        var side = new BrepFaceUse(face, body.GetFace(face).FirstSideIsReversed);
        return ReadNormal(body, side, edge);
    }

    private static Vector3d ReadNormal(Brep body, BrepFaceUse side, BrepEdgeId edge) =>
        body.TryGetFaceNormalAtEdge(side, edge, out var result) ? result.Normal.Direction
            : throw new InvalidOperationException("The test face needs a regular boundary normal.");

    private static double SignedTwiceArea(BrepMesh mesh) => mesh.Triangles.Sum(triangle =>
    {
        var a = mesh.Vertices[triangle.A];
        var b = mesh.Vertices[triangle.B];
        var c = mesh.Vertices[triangle.C];
        return (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);
    });

    private static double BoxDifference(Bounds2d a, Bounds2d b) => Math.Max(a.Min.OffsetFrom(b.Min).Length, a.Max.OffsetFrom(b.Max).Length);
}
