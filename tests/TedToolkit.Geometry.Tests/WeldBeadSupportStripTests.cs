using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadSupportStripTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_trim_the_cylinder_or_plate_to_the_fitted_weld_boundaries(bool useCylinder)
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(leader, new(cylinder), new(plane));
        var interval = new ParameterInterval(-.3, .6);
        const double tolerance = 1e-5;
        var madeFace = evaluator.TryFitSectionFace(interval, 2, 2, 0, tolerance / 4, out var result, out var failure);
        await Assert.That(madeFace).IsTrue().Because(failure.ToString());
        var madeStart = evaluator.TryCreateTransverseCut(interval.Min, 2, 2, 0, tolerance / 4, out var start, out failure);
        await Assert.That(madeStart).IsTrue().Because(failure.ToString());
        var madeEnd = evaluator.TryCreateTransverseCut(interval.Max, 2, 2, 0, tolerance / 4, out var end, out failure);
        await Assert.That(madeEnd).IsTrue().Because(failure.ToString());

        ISurface3d support = useCylinder ? cylinder : plane;
        var face = result!;
        var toe = useCylinder ? face.FirstToe : face.SecondToe;
        var startCut = useCylinder ? start!.FirstSupportCurve : start!.SecondSupportCurve;
        var endCut = useCylinder ? end!.FirstSupportCurve : end!.SecondSupportCurve;
        var built = BrepPrimitives.TryCreateWeldSupportStrip(support, face.Root, toe, startCut, endCut, tolerance, out var strip);
        await Assert.That(built).IsTrue();
        var sheet = BrepConverter.ToKernel(BrepConverter.ToRecord(strip!), validateTopology: true);
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.Edges.Length).IsEqualTo(4);
        await Assert.That(sheet.GetFaceLoopUvOrientation(new(0), new(0))).IsEqualTo(BrepLoopOrientation.Counterclockwise);
        await Assert.That(sheet.GetSurfaceArea(1e-6)).IsEqualTo(useCylinder ? 9d : 7.2d).Within(2e-3);
    }

    [Test]
    public async Task Should_cap_the_cut_in_the_plane_normal_to_the_joint()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(leader, new(cylinder), new(plane));
        var cut = evaluator.TryCreateTransverseCut(.2, 2, 2, 0, 1e-6, out var result, out var failure);
        await Assert.That(cut).IsTrue().Because(failure.ToString());
        var created = BrepPrimitives.TryCreateWeldCutCap(result!, 1e-6, out var cap, reverseNormal: true);
        await Assert.That(created).IsTrue();
        var face = cap!.GetFace(new(0));
        var planeSupport = face.Plane!;
        await Assert.That(planeSupport.AxisU.Cross(planeSupport.AxisV).Dot(result!.Station.Tangent)).IsEqualTo(-1).Within(1e-12);
        await Assert.That(cap.Edges.Length).IsEqualTo(3);
        await Assert.That(cap.GetSurfaceArea(1e-6)).IsEqualTo(2).Within(1e-7);
    }

    [Test]
    public async Task Should_close_a_detached_weld_on_a_circular_plate_to_cylinder_joint()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(leader, new(cylinder), new(plane));
        var built = evaluator.TryBuildSquareEndedSolid(new(-.3, .6), 2, 2, 0, 1e-4, out var solid, out var failure);
        await Assert.That(built).IsTrue().Because(failure.ToString());
        var body = BrepConverter.ToKernel(BrepConverter.ToRecord(solid!), validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        const double exactVolume = 2 * (5 - 2d / 3) * .9;
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(exactVolume).Within(2e-3);
    }
}
