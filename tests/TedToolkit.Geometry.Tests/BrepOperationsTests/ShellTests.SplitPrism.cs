using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class ShellTests
{
    [Test]
    [Arguments(false, false, false)]
    [Arguments(true, false, false)]
    [Arguments(false, false, true)]
    [Arguments(true, false, true)]
    [Arguments(false, true, false)]
    [Arguments(false, true, true)]
    [Arguments(true, true, true)]
    public async Task Should_retain_both_cavities_when_the_inset_consumes_a_narrow_prism_neck(bool move, bool openBottom, bool openTop)
    {
        const double height = 4;
        const double wall = .75;
        var placement = SplitPrismPlacement(move);
        var source = CreateNarrowNeckPrism(height);
        var openings = new List<BrepFaceId>();
        var sourceFaces = source.Faces.ToArray();
        if (openBottom)
            openings.Add(CapAt(0));
        if (openTop)
            openings.Add(CapAt(height));
        source = source.Transform(placement);
        var native = await ReadNativeSplitPrismSection();
        var shell = BrepOperations.ShellWithHistory(BrepConverter.ToRecordWithRadialUses(source), -wall, openings.ToArray());
        shell.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(shell.Body);

        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, openings.Count == 0 ? (int)native[1] : 0));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(36 * height - native[3] * (height - (2 - openings.Count) * wall)).Within(1e-7);
        // Both inset heads have six faces before opening, including a single wall across each mouth.
        await Assert.That(body.Faces.Length).IsEqualTo(source.Faces.Length + 12 - 2 * openings.Count);
        await Assert.That(shell.History.Faces.Count(face => face.Origins.Any(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset)))
            .IsEqualTo(12 - 2 * openings.Count);
        await Assert.That(shell.History.Faces.Count(face => face.Origins.Count(origin => origin.Kind == BrepHistoryFaceOriginKind.Offset) == 2))
            .IsEqualTo(2);
        var left = body.ClassifyPoint(placement.Transform(new Point3d(2, 2, 2))).Region;
        var right = body.ClassifyPoint(placement.Transform(new Point3d(10, 2, 2))).Region;
        var neck = body.ClassifyPoint(placement.Transform(new Point3d(6, 2, 2))).Region;
        await Assert.That(left).IsNotNull();
        await Assert.That(right).IsNotNull();
        await Assert.That(neck).IsNotNull();
        await Assert.That(body.GetRegion(neck!.Value).IsVoid).IsFalse();
        if (openings.Count > 0)
        {
            await Assert.That(left).IsEqualTo(right);
            await Assert.That(body.GetRegion(left!.Value).IsExterior).IsTrue();
            foreach (var opening in openings)
            {
                var cap = Array.FindIndex(shell.History.Faces.ToArray(), face => face.Origins.Contains(BrepHistoryFaceOrigin.Face(0, opening.Index)));
                await Assert.That(body.GetFace(new(cap)).Loops.Length).IsEqualTo(3);
            }
        }
        else
        {
            await Assert.That(left).IsNotEqualTo(right);
            await Assert.That(body.GetRegion(left!.Value).IsVoid).IsTrue();
            await Assert.That(body.GetRegion(right!.Value).IsVoid).IsTrue();
        }

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(shell.Body));
        await Assert.That((mesh.OpenEdges, mesh.InvalidEdges, mesh.Euler)).IsEqualTo((0, 0, 6 - 4 * openings.Count));

        BrepFaceId CapAt(double level) => new(Array.FindIndex(sourceFaces, face => face.NurbsForm.ControlPoints.ToArray()
            .All(point => Math.Abs(point.Z - level) < 1e-9)));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_return_both_material_components_of_a_split_prism_solid_offset(bool move)
    {
        const double height = 4;
        const double wall = .75;
        var placement = SplitPrismPlacement(move);
        var source = CreateNarrowNeckPrism(height).Transform(placement);
        var native = await ReadNativeSplitPrismSection();
        var offset = BrepOperations.OffsetSolid(BrepConverter.ToRecordWithRadialUses(source), -wall);
        offset.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(offset);

        await Assert.That(result.GetMaterialCensus()).IsEqualTo(((int)native[1], 0));
        await Assert.That(result.Faces.Length).IsEqualTo(12);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(native[3] * (height - 2 * wall)).Within(1e-7);
        var left = result.ClassifyPoint(placement.Transform(new Point3d(2, 2, 2))).Region;
        var right = result.ClassifyPoint(placement.Transform(new Point3d(10, 2, 2))).Region;
        var neck = result.ClassifyPoint(placement.Transform(new Point3d(6, 2, 2))).Region;
        await Assert.That(left).IsNotNull();
        await Assert.That(right).IsNotNull();
        await Assert.That(neck).IsNotNull();
        await Assert.That(left).IsNotEqualTo(right);
        await Assert.That(result.GetRegion(left!.Value).IsVoid).IsFalse();
        await Assert.That(result.GetRegion(right!.Value).IsVoid).IsFalse();
        await Assert.That(result.GetRegion(neck!.Value).IsExterior).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_inset_a_connected_nonconvex_polygonal_prism(bool move)
    {
        var placement = SplitPrismPlacement(move);
        var source = CreatePolygonalPrism([new(0, 0, 0), new(8, 0, 0), new(8, 4, 0), new(4, 4, 0),
            new(4, 8, 0), new(0, 8, 0)], 4).Transform(placement);
        var offset = BrepOperations.OffsetSolid(BrepConverter.ToRecordWithRadialUses(source), -.5);
        offset.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(offset);

        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(99).Within(1e-7);
        var arm = result.ClassifyPoint(placement.Transform(new Point3d(2, 6, 2))).Region;
        var notch = result.ClassifyPoint(placement.Transform(new Point3d(6, 6, 2))).Region;
        var consumed = result.ClassifyPoint(placement.Transform(new Point3d(.1, 2, 2))).Region;
        await Assert.That(arm).IsNotNull();
        await Assert.That(notch).IsNotNull();
        await Assert.That(result.GetRegion(arm!.Value).IsVoid).IsFalse();
        await Assert.That(result.GetRegion(notch!.Value).IsExterior).IsTrue();
        await Assert.That(consumed).IsEqualTo(notch);
    }

    private static Brep CreateNarrowNeckPrism(double height)
    {
        Point3d[] outline = [new(0, 0, 0), new(4, 0, 0), new(4, 1.5, 0), new(8, 1.5, 0), new(8, 0, 0),
            new(12, 0, 0), new(12, 4, 0), new(8, 4, 0), new(8, 2.5, 0), new(4, 2.5, 0), new(4, 4, 0), new(0, 4, 0)];
        return CreatePolygonalPrism(outline, height);
    }

    private static Brep CreatePolygonalPrism(Point3d[] outline, double height)
    {
        var curves = outline.Select((point, i) => new LineSegment3d(point, outline[(i + 1) % outline.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateLinearSweep(curves, new(0, 0, 1), height);
    }

    private static Transform3d SplitPrismPlacement(bool move) =>
        move ? new(new(23, -4, 7), new(0, 1, 0), new(0, 0, 1)) : Transform3d.Identity;

    private static async Task<double[]> ReadNativeSplitPrismSection() =>
        (await SolidCoreReference.ReadObservations("primitive_boundary_cases", "TEDTOOLKIT_PRIMITIVE_BOUNDARY_CASES_REFERENCE"))["neck-splits"];
}
