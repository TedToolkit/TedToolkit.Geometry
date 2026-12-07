namespace TedToolkit.Geometry.Tests;

internal sealed class PrepareAnalyticIntersectionPatchTests
{
    /// <summary>Verifies the bounded affine and radial construction of SSI chart geometry against pinned native shapes.</summary>
    [Test]
    [Arguments("ssi-shape-plane")]
    [Arguments("ssi-shape-cylinder")]
    [Arguments("ssi-shape-cone")]
    [Arguments("ssi-shape-sphere")]
    [Arguments("ssi-shape-torus")]
    public async Task Should_match_the_pinned_shape_control_nets_and_parameterized_jets(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (patch, analyticDomain) = Build(name);
        var surface = patch.Surface;
        await Assert.That(surface.DegreeU).IsEqualTo((int)expected[0]);
        await Assert.That(surface.DegreeV).IsEqualTo((int)expected[1]);
        await Assert.That(surface.ControlPointCountU).IsEqualTo((int)expected[2]);
        await Assert.That(surface.ControlPointCountV).IsEqualTo((int)expected[3]);
        var firstAngle = name == "ssi-shape-plane" ? 1 : Math.PI / 180;
        var secondAngle = name is "ssi-shape-sphere" or "ssi-shape-torus" ? Math.PI / 180 : 1;
        await Assert.That(analyticDomain.Min.X).IsEqualTo(firstAngle * expected[4]).Within(1e-14);
        await Assert.That(analyticDomain.Max.X).IsEqualTo(firstAngle * expected[5]).Within(1e-14);
        await Assert.That(analyticDomain.Min.Y).IsEqualTo(secondAngle * expected[6]).Within(1e-14);
        await Assert.That(analyticDomain.Max.Y).IsEqualTo(secondAngle * expected[7]).Within(1e-14);
        await Assert.That(patch.Pieces.Length).IsEqualTo((int)expected[8]);
        await Assert.That(patch.ClosedDirections.HasFlag(SurfaceSeamDirections.U)).IsEqualTo(expected[9] == 1);
        await Assert.That(patch.ClosedDirections.HasFlag(SurfaceSeamDirections.V)).IsEqualTo(expected[10] == 1);
        await Assert.That(patch.CollapsedSides != SurfaceBoundarySides.None).IsEqualTo(expected[11] == 1);

        var bounds = surface.ActiveSurfaceBounds;
        var at = 12;
        foreach (var cell in patch.Pieces.ToArray())
        {
            var section = cell.Surface;
            var min = bounds.Evaluate(expected[at], expected[at + 1]);
            var max = bounds.Evaluate(expected[at + 2], expected[at + 3]);
            await Assert.That(section.ActiveSurfaceBounds.Min.OffsetFrom(min).Length).IsLessThanOrEqualTo(3e-13);
            await Assert.That(section.ActiveSurfaceBounds.Max.OffsetFrom(max).Length).IsLessThanOrEqualTo(3e-13);
            at += 4;
            for (var i = 0; i < section.ControlPoints.Length; i++, at += 4)
            {
                var point = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
                var weight = section.Weights.IsEmpty ? 1 : section.Weights[i];
                await Assert.That(section.ControlPoints[i].OffsetFrom(point).Length).IsLessThanOrEqualTo(4e-12);
                await Assert.That(weight).IsEqualTo(expected[at + 3]).Within(4e-13);
            }
        }
        for (; at < expected.Length; at += 11)
        {
            var uv = bounds.Evaluate(expected[at], expected[at + 1]);
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(new(expected[at + 2], expected[at + 3], expected[at + 4])).Length)
                .IsLessThanOrEqualTo(4e-12);
            await Assert.That(du.Scale(bounds.Width).Subtract(new(expected[at + 5], expected[at + 6], expected[at + 7])).Length)
                .IsLessThanOrEqualTo(2e-10);
            await Assert.That(dv.Scale(bounds.Height).Subtract(new(expected[at + 8], expected[at + 9], expected[at + 10])).Length)
                .IsLessThanOrEqualTo(2e-10);
        }
        await Assert.That(at).IsEqualTo(expected.Length);
    }

    private static (PreparedSplineIntersectionPatch Patch, Bounds2d AngleDomain) Build(string name)
    {
        if (!Frame3d.TryCreateFromStep(new(-3.25, 1.9, 5.7), new(.36, -.48, .8), new(.8, .6, 0), out var frame))
            throw new InvalidOperationException("Could not construct the test frame.");
        if (name == "ssi-shape-plane")
        {
            var plane = new PlanarSurface3d(frame.Origin, frame.XAxis.Scale(2),
                frame.XAxis.Scale(.35).Add(frame.YAxis.Scale(1.3)));
            var domain = new Bounds2d(-1.1, .2, 2.4, 1.9);
            return (SurfaceIntersections.PrepareAnalyticIntersectionPatch(plane, domain), domain);
        }

        const double radians = Math.PI / 180;
        (IBrepFaceLabel Label, Bounds2d Domain) input = name switch
        {
            "ssi-shape-cylinder" => (new CylinderFaceLabel(frame, 1.3), new(-30 * radians, -.25, 110 * radians, 1.75)),
            "ssi-shape-cone" => (new ConeFaceLabel(frame, 0, 27 * radians), new(0, 0, Math.Tau, 2.5)),
            "ssi-shape-sphere" => (new SphereFaceLabel(frame, 2), new(20 * radians, -Math.PI / 2, 145 * radians, Math.PI / 2)),
            "ssi-shape-torus" => (new TorusFaceLabel(frame, 2.2, .37, 0), new(-40 * radians, -55 * radians, 120 * radians, 115 * radians)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var form = SurfaceSplineForm.CreateOnOwnArcs(input.Label, input.Domain);
        return (SurfaceIntersections.PrepareAnalyticIntersectionPatch(form), input.Domain);
    }
}
