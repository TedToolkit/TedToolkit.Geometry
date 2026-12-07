namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class RevolvedSplineSupportFittingTests
{
    /// <summary>Certifies the cylinder's original rational wall when its upper plane is tilted 20 degrees.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_cylinder_of_a_slanted_rim_in_either_chart_order(bool movedAndTransposed)
    {
        var frame = ReadSlantedCylinderFrame(movedAndTransposed);
        var wall = CreateSlantedCylinderWall(frame);
        var chart = movedAndTransposed ? wall.SwapUV() : wall;

        await Assert.That(chart.TryRecognizeAnalyticSupport(0, out var recognized)).IsTrue();
        await Assert.That(recognized!.IsCertified).IsTrue();
        var cylinder = (CylinderSurface3d)recognized.Support;
        await Assert.That(cylinder.Radius).IsEqualTo(10d).Within(1e-10);
        await Assert.That(Math.Abs(cylinder.Frame.ZAxis.Dot(frame.ZAxis))).IsEqualTo(1d).Within(1e-12);
        await Assert.That(cylinder.Frame.Origin.OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsLessThan(1e-10);

        var top = wall.CreateIsoCurveAtV(wall.DomainV.End);
        var angle = 20 * Math.PI / 180;
        var normal = frame.ZAxis.Scale(Math.Cos(angle)).Add(frame.YAxis.Scale(-Math.Sin(angle)));
        var planeOrigin = frame.Origin.Along(frame.ZAxis, 25);
        for (var i = 0; i <= 8; i++)
        {
            var station = Math.FusedMultiplyAdd(top.DomainEnd - top.DomainStart, i / 8d, top.DomainStart);
            var point = top.Evaluate(station);
            await Assert.That(Math.Abs(point.OffsetFrom(planeOrigin).Dot(normal))).IsLessThan(1e-10);
            await Assert.That(point.OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsEqualTo(10d).Within(1e-10);
        }
    }

    /// <summary>Rejects a noncylindrical control net even when the altered rulings stay parallel and their weights still match.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_perturbed_radial_profile_with_parallel_rulings(bool movedAndTransposed)
    {
        var frame = ReadSlantedCylinderFrame(movedAndTransposed);
        var wall = CreateSlantedCylinderWall(frame);
        var controls = wall.ControlPoints.ToArray();
        var ruling = controls[3].OffsetFrom(controls[2]);
        controls[2] = controls[2].Along(frame.XAxis, .01);
        controls[3] = controls[3].Along(frame.XAxis, .01);
        await Assert.That(controls[3].OffsetFrom(controls[2]).Subtract(ruling).Length).IsLessThan(1e-12);
        var disturbed = new BSplineSurface(wall.DegreeU, wall.DegreeV, controls, wall.KnotsU, wall.KnotsV, wall.Weights);
        var chart = movedAndTransposed ? disturbed.SwapUV() : disturbed;

        await Assert.That(chart.TryRecognizeAnalyticSupport(0, out var recognized)).IsFalse();
        await Assert.That(recognized).IsNull();
    }

    /// <summary>Checks the cylinder radius independently of height, including an upper seam displaced off the cylinder.</summary>
    [Test]
    [Arguments(1e8, false)]
    [Arguments(1e8, true)]
    [Arguments(1e12, false)]
    [Arguments(1e12, true)]
    public async Task Should_reject_a_tall_wall_with_radially_displaced_seam_controls(double height, bool keepRulingsParallel)
    {
        var frame = Frame3d.Identity;
        var wall = CreateSlantedCylinderWall(frame, height);
        await Assert.That(wall.TryRecognizeAnalyticSupport(0, out var honest)).IsTrue();
        await Assert.That(honest!.IsCertified).IsTrue();
        await Assert.That(((CylinderSurface3d)honest.Support).Radius).IsEqualTo(10d).Within(1e-10);

        var controls = wall.ControlPoints.ToArray();
        controls[1] = controls[1].Along(frame.XAxis, .001);
        controls[^1] = controls[^1].Along(frame.XAxis, .001);
        if (keepRulingsParallel)
        {
            controls[0] = controls[0].Along(frame.XAxis, .001);
            controls[^2] = controls[^2].Along(frame.XAxis, .001);
        }
        var disturbed = new BSplineSurface(wall.DegreeU, wall.DegreeV, controls, wall.KnotsU, wall.KnotsV, wall.Weights);
        var movedSeam = disturbed.Evaluate(wall.DomainU.Start, wall.DomainV.End);
        await Assert.That(movedSeam.X).IsEqualTo(10.001).Within(1e-12);
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(0, out var recognized)).IsFalse();
        await Assert.That(recognized).IsNull();
    }

    /// <summary>Allows for representable radial controls after a large transverse translation.</summary>
    [Test]
    public async Task Should_certify_the_slanted_cylinder_after_a_large_radial_translation()
    {
        if (!Frame3d.TryCreateFromStep(new(1e10, -2e10, 7), new(0, 0, 1), new(Math.Cos(.31), Math.Sin(.31), 0), out var frame))
            throw new InvalidOperationException("The test needs a translated frame.");
        var wall = CreateSlantedCylinderWall(frame);

        await Assert.That(wall.TryRecognizeAnalyticSupport(0, out var recognized)).IsTrue();
        await Assert.That(recognized!.IsCertified).IsTrue();
        var cylinder = (CylinderSurface3d)recognized.Support;
        await Assert.That(cylinder.Radius).IsEqualTo(10d).Within(1e-4);
        await Assert.That(Math.Abs(cylinder.Frame.ZAxis.Dot(frame.ZAxis))).IsEqualTo(1d).Within(1e-12);
        await Assert.That(cylinder.Frame.Origin.OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsLessThan(1e-4);
    }

    private static BSplineSurface CreateSlantedCylinderWall(Frame3d frame, double height = 25) =>
        BrepPrimitives.CreateConeWithEllipticEnds(frame, 10, 10, height, default, new(0, 20)).GetFace(new(0)).NurbsForm;

    private static Frame3d ReadSlantedCylinderFrame(bool moved)
    {
        if (!moved)
            return Frame3d.Identity;
        if (!Frame3d.TryCreateFromStep(new(31, -18, 9), new(1, 2, 3), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The test needs a regular tilted frame.");
        return frame;
    }

    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("ring torus")]
    public async Task Should_fit_a_perturbed_rotational_support_on_a_translated_tilted_axis(string kind)
    {
        if (!Frame3d.TryCreateFromStep(new(14, -18, 31), new(1, 2, 3), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The test needs a regular axis frame.");
        var original = (kind switch
        {
            "cylinder" => SurfaceOfRevolution3d.CreateBoundedCylinder(frame, 3, 6),
            "cone" => SurfaceOfRevolution3d.CreateCone(frame, 3, 1.5, 6),
            _ => SurfaceOfRevolution3d.CreateTorus(frame, 6, 1.8),
        }).ToBSplineSurface();
        var points = original.ControlPoints.ToArray();
        var interior = original.ControlPointCountU / 2 * original.ControlPointCountV + original.ControlPointCountV / 2;
        points[interior] = points[interior].Along(frame.XAxis, .003);
        var disturbed = new BSplineSurface(original.DegreeU, original.DegreeV, points, original.KnotsU, original.KnotsV, original.Weights);
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(0, out _)).IsFalse();
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(1e-6, out _)).IsFalse();
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(.015, out var match)).IsTrue();
        await Assert.That(match!.IsCertified).IsFalse();
        await Assert.That(match.MaximumSampleDeviation!.Value).IsGreaterThan(0);
        await Assert.That(match.MaximumSampleDeviation!.Value).IsLessThan(.015);
        var supportFrame = match.Support switch
        {
            CylinderSurface3d cylinder when kind == "cylinder" => cylinder.Frame,
            ConeSurface3d cone when kind == "cone" => cone.Frame,
            TorusSurface3d torus when kind == "ring torus" => torus.Frame,
            _ => throw new InvalidOperationException($"Expected {kind}, received {match.Support.GetType().Name}."),
        };
        await Assert.That(Math.Abs(supportFrame.ZAxis.Dot(frame.ZAxis))).IsGreaterThan(1 - 1e-6);
        await Assert.That(supportFrame.Origin.OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsLessThan(.006);
        if (match.Support is CylinderSurface3d tube)
            await Assert.That(tube.Radius).IsEqualTo(3).Within(.003);
        else if (match.Support is ConeSurface3d taper)
            await Assert.That(Math.Abs(taper.Slope)).IsEqualTo(.25).Within(.003);
        else if (match.Support is TorusSurface3d ring)
        {
            await Assert.That(ring.MajorRadius).IsEqualTo(6).Within(.003);
            await Assert.That(ring.MinorRadius).IsEqualTo(1.8).Within(.003);
        }
    }
}
