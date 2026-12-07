namespace TedToolkit.Geometry.Tests;

internal sealed partial class ProjectedCurveTests
{
    /// <summary>Checks the two native placement orders for edits of the projection and its source.</summary>
    [Test]
    [Arguments("parallel", false)]
    [Arguments("parallel", true)]
    [Arguments("rotation", false)]
    [Arguments("rotation", true)]
    [Arguments("perspective", false)]
    [Arguments("perspective", true)]
    public async Task Should_match_native_projected_curve_placement(string kind, bool applyScale)
    {
        var reference = await ReadReference();
        var original = CreateSample(kind);
        await Assert.That(ReferenceEquals(original.Transform(Frame3d.Identity), original)).IsTrue();
        var moved = original.Transform(CreatePlacement(), applyScale ? new Vector3d(2, 3, .5) : null);
        var label = applyScale ? "scaled" : "rigid";
        await CheckSample(moved, 2.75, reference[$"{label}-{kind}"]);
        await CheckSample(original, 2.75, reference[kind]);
    }

    /// <summary>Checks that placement reaches both projection definitions and the innermost control net.</summary>
    [Test]
    public async Task Should_match_native_nested_projection_placement()
    {
        var reference = await ReadReference();
        var outer = new ProjectedCurve3d(CreateKnotSample(), PlaneProjection3d.Parallel(new(0, .5, 0), new(0, 1, 0)));
        var moved = outer.Transform(CreatePlacement());
        await CheckSample(moved, 2.75, reference["rigid-nested"]);
        await Assert.That(moved.SourceCurve is ProjectedCurve3d).IsTrue();
    }

    /// <summary>Checks native trim, reversal and reparameterization with jets in the edited parameter domains.</summary>
    [Test]
    public async Task Should_match_native_immutable_parameter_edits()
    {
        var reference = await ReadReference();
        var original = CreateKnotSample();
        var reparameterized = original.Reparameterize(new(-3, 9));
        await CheckSample(reparameterized, 0, reference["edit-domain"]);
        await Assert.That(reparameterized.Projection).IsEqualTo(original.Projection);
        var (reversed, interval) = original.Reverse(new(2.25, 4));
        var sourceInterval = reference["edit-reflected"];
        await Assert.That(interval).IsEqualTo(new ParameterInterval(sourceInterval[0], sourceInterval[1]));
        await CheckSample(reversed, 4.25, reference["edit-reversed"]);
        var trimmed = original.Extract(new(2.5, 4.5));
        await CheckSample(trimmed, 3.5, reference["edit-trimmed"]);
        await Assert.That(original.DomainStart).IsEqualTo(2);
        await Assert.That(original.DomainEnd).IsEqualTo(5);
    }

    /// <summary>Checks projected-curve knot queries against the source's corner hidden by the projection.</summary>
    [Test]
    public async Task Should_read_source_knot_multiplicities_and_continuity()
    {
        var reference = await ReadReference();
        var expectedKnots = reference["edit-knots"];
        var original = CreateKnotSample();
        await Assert.That(original.GetSourceKnotCount()).IsEqualTo((int)expectedKnots[0]);
        var knots = original.GetSourceKnots();
        await Assert.That(knots.Length).IsEqualTo(3);
        for (var i = 0; i < knots.Length; i++)
            await Assert.That(knots[i]).IsEqualTo((expectedKnots[2 * i + 1], (int)expectedKnots[2 * i + 2]));
        await Assert.That(original.GetSourceKnots(new(2.5, 4.5))).IsEquivalentTo([(3d, 2)]);

        var (minimum, classifications) = original.GetSourceKnotContinuities();
        var expectedContinuities = reference["edit-continuity"];
        await Assert.That(minimum).IsEqualTo(ReadNativeOrder(expectedContinuities[0]));
        await Assert.That(classifications.Length).IsEqualTo(3);
        for (var i = 0; i < classifications.Length; i++)
            await Assert.That(classifications[i].Continuity).IsEqualTo(ReadNativeOrder(expectedContinuities[i + 1]));
        await Assert.That(original.EvaluateJet(3, SplineKnotSide.Left).FirstDerivative)
            .IsEqualTo(original.EvaluateJet(3, SplineKnotSide.Right).FirstDerivative);

        static CurveContinuity ReadNativeOrder(double order) => order switch
        {
            1 => default,
            2 => new(CurveContinuityOrder.Position, CurveContinuityOrder.Position),
            _ => throw new InvalidOperationException("Unexpected native continuity in the corner fixture."),
        };
    }

    /// <summary>Checks independent derivatives and certified enclosures after editing an analytic source.</summary>
    [Test]
    public async Task Should_extract_reverse_and_rescale_a_projected_analytic_source()
    {
        var source = new ProjectedCurve3d(new Ellipse3d(Frame3d.Identity, 2, 1),
            PlaneProjection3d.Parallel(new(0, 0, 2), new(0, .5, 1)));
        var mapped = source.Extract(new(.25, 2.25)).Reverse().Reparameterize(new(-1, 3));
        var expected = source.EvaluateJet(1.75);
        var actual = mapped.EvaluateJet(0);
        await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(actual.FirstDerivative.Subtract(expected.FirstDerivative.Scale(-.5)).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(actual.SecondDerivative.Subtract(expected.SecondDerivative.Scale(.25)).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(CertifiedCurveSegments.TryRead(mapped, new(-1, 3), false, 1, out _)).IsTrue();
        await Assert.That(CertifiedCurveSegments.TryGetPoint(mapped, 0, SplineKnotSide.Right, out var point)).IsTrue();
        await Assert.That(point.X.Low).IsLessThanOrEqualTo(actual.Position.X);
        await Assert.That(point.X.High).IsGreaterThanOrEqualTo(actual.Position.X);
    }

    /// <summary>Keeps signed homogeneous weights and the two one-sided values at a complete interior break.</summary>
    [Test]
    public async Task Should_preserve_signed_homogeneous_controls_and_reversed_knot_sides()
    {
        var spline = new HomogeneousBSplineCurve(1,
            [new(new(-1, 0, -2), -1), new(new(-2, 0, -2), -1), new(new(6, 0, 3), 1), new(new(9, 0, 3), 1)],
            [0, 0, .5, .5, 1, 1]);
        var source = new ProjectedCurve3d(spline, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        var edited = source.Reverse().Reparameterize(new(2, 6));
        var retained = (HomogeneousBSplineCurve)edited.SourceCurve;
        await Assert.That(retained.ControlPoints[0].Weight).IsEqualTo(1);
        await Assert.That(retained.ControlPoints[^1].Weight).IsEqualTo(-1);
        await Assert.That(edited.Evaluate(4, SplineKnotSide.Left).X).IsEqualTo(source.Evaluate(.5, SplineKnotSide.Right).X);
        await Assert.That(edited.Evaluate(4, SplineKnotSide.Right).X).IsEqualTo(source.Evaluate(.5, SplineKnotSide.Left).X);
    }

    private static ProjectedCurve3d CreateKnotSample() =>
        new(new BSplineCurve(2, [new(0, 0, 1), new(.5, 0, 1), new(1, 0, 1), new(2, 0, 2), new(3, 0, 3)],
                [2, 2, 2, 3, 3, 5, 5, 5]),
            PlaneProjection3d.Parallel(default, new(0, 0, 1)));

    private static Frame3d CreatePlacement() =>
        Frame3d.TryCreate(new(2, -1, 1), new(0, 1, 0), new(-1, 0, 0), out var placement)
            ? placement : throw new InvalidOperationException("Cannot create the placement fixture.");
}
