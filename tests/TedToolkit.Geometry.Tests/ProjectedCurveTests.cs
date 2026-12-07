namespace TedToolkit.Geometry.Tests;

internal sealed partial class ProjectedCurveTests
{
    /// <summary>Checks native positions and affine jets while preserving the nonunit source domain.</summary>
    [Test]
    [Arguments("parallel")]
    [Arguments("rotation")]
    [Arguments("perspective")]
    public async Task Should_match_native_projection(string name)
    {
        var expected = (await ReadReference())[name];
        await CheckSample(CreateSample(name), 2.75, expected);
    }

    /// <summary>Checks the true parametric derivatives of a central projection against its rational equation.</summary>
    [Test]
    public async Task Should_differentiate_perspective_projection_through_third_order()
    {
        var projection = PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default);
        var source = new LineSegment3d(new(1, 2, 2), new(2, 1, 3));
        var curve = new ProjectedCurve3d(source, projection);
        const double t = .25;
        var depth = 2 + t;
        var jet = curve.EvaluateJet(t);
        await Close(jet.Position.X, jet.Position.Y, jet.Position.Z, [(1 + t) / depth, (2 - t) / depth, 1], 0);
        await Close(jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z, [1 / (depth * depth), -4 / (depth * depth), 0], 0);
        await Close(jet.SecondDerivative.X, jet.SecondDerivative.Y, jet.SecondDerivative.Z, [-2 / Math.Pow(depth, 3), 8 / Math.Pow(depth, 3), 0], 0);
        var third = jet.ThirdDerivative ?? throw new InvalidOperationException("The source jet has a third derivative.");
        await Close(third.X, third.Y, third.Z, [6 / Math.Pow(depth, 4), -24 / Math.Pow(depth, 4), 0], 0);
    }

    /// <summary>Rejects singular rays and degenerate rotation axes.</summary>
    [Test]
    public async Task Should_reject_degenerate_projections_and_report_an_eye_plane_pole()
    {
        var source = new LineSegment3d(new(1, 2, -1), new(1, 2, 1));
        var curve = new ProjectedCurve3d(source, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        await Assert.That(() => curve.Evaluate(.5)).Throws<ArithmeticException>();
        await Assert.That(() => curve.EvaluateJet(.5)).Throws<ArithmeticException>();
        await Assert.That(CertifiedCurveSegments.TryRead(curve, new(0, 1), false, 0, out _)).IsFalse();
        await Assert.That(CertifiedCurveSegments.TryRead(curve, new(0, .25), false, 0, out _)).IsTrue();
        await Assert.That(CertifiedCurveSegments.TryRead(curve, new(.75, 1), false, 0, out _)).IsTrue();
        var invalid = PlaneProjection3d.Rotation(default, new(1, 1, 1), new(2, 2, 2));
        await Assert.That(() => new ProjectedCurve3d(source, invalid)).Throws<ArgumentException>();
    }

    /// <summary>Replays projected conic contact summaries in both operand orders, including an edge-on projection.</summary>
    [Test]
    public async Task Should_match_native_unique_meeting_certificate_for_parallel_projected_conics()
    {
        var reference = await ReadReference();
        var whole = new ParameterInterval(0, Math.Tau);
        var clipA = new ParameterInterval(.3, 2.9);
        var clipB = new ParameterInterval(.4, 2.6);
        foreach (var (name, direction, rangeA, rangeB) in new[]
        {
            ("conic-single", new Vector3d(0, .5, 1), clipA, clipB),
            ("conic-double", new Vector3d(0, .5, 1), whole, whole),
            ("conic-edge-on", new Vector3d(1, 0, 0), clipA, clipB),
        })
        {
            var (a, b) = CreateConics(PlaneProjection3d.Parallel(new(0, 0, 1), direction));
            var expected = reference[name];
            await Assert.That(a.CanCertifyAtMostOneMeeting(rangeA, b, rangeB)).IsEqualTo(expected[0] == 1).Because(name);
            await Assert.That(b.CanCertifyAtMostOneMeeting(rangeB, a, rangeA)).IsEqualTo(expected[1] == 1).Because(name);
        }
    }

    /// <summary>Preserves distinct left and right limits of a full-multiplicity spline knot.</summary>
    [Test]
    public async Task Should_preserve_knot_side_when_reading_projected_bezier_points()
    {
        var source = BSplineCurve.FromControlNet(1, [new(1, 0, 2), new(2, 0, 2), new(6, 0, 3), new(9, 0, 3)],
            [0, 0, .5, .5, 1, 1]);
        var curve = new ProjectedCurve3d(source, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        foreach (var (side, expected) in new[] { (SplineKnotSide.Left, 1d), (SplineKnotSide.Right, 2d) })
        {
            await Assert.That(curve.Evaluate(.5, side).X).IsEqualTo(expected);
            await Assert.That(CertifiedCurveSegments.TryGetPoint(curve, .5, side, out var point)).IsTrue();
            await Assert.That(point.X.Low).IsLessThanOrEqualTo(expected);
            await Assert.That(point.X.High).IsGreaterThanOrEqualTo(expected);
        }
    }

    /// <summary>Checks contact proof with a skew projected basis and two geometrically distinct meetings off the clip.</summary>
    [Test]
    public async Task Should_certify_a_clipped_oblique_projection_while_preserving_both_full_curve_meetings()
    {
        var (a, b) = CreateConics(PlaneProjection3d.Parallel(new(0, 0, 1), new(.5, .25, 1), new(.75, .5, 1)));
        var whole = new ParameterInterval(0, Math.Tau);
        await Assert.That(a.CanCertifyAtMostOneMeeting(new(.3, 2.9), b, new(.4, 2.6))).IsTrue();
        await Assert.That(a.CanCertifyAtMostOneMeeting(whole, b, whole)).IsFalse();
        var ta = Math.Acos(.025);
        var tb = Math.PI - ta;
        var upper = a.Evaluate(ta);
        var lower = a.Evaluate(Math.Tau - ta);
        await Assert.That(upper.OffsetFrom(b.Evaluate(tb)).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(lower.OffsetFrom(b.Evaluate(Math.Tau - tb)).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(upper.OffsetFrom(lower).Length).IsGreaterThan(.5);
    }

    private static (ProjectedCurve3d, ProjectedCurve3d) CreateConics(PlaneProjection3d projection)
    {
        var first = new Ellipse3d(Frame3d.Identity, 1, 1);
        if (!Ellipse3d.TryCreate(new(.05, 0, 0), 1, 1, out var second))
            throw new InvalidOperationException("Cannot create the translated conic.");
        return (new(first, projection), new(second, projection));
    }

    private static ProjectedCurve3d CreateSample(string name)
    {
        var source = new BSplineCurve(2, [new(1, 2, 2), new(1.5, 0, 3), new(2, 1, 4)], [2, 2, 2, 5, 5, 5]);
        var origin = new Point3d(0, 0, 1);
        var projection = name switch
        {
            "parallel" => PlaneProjection3d.Parallel(origin, new(0, 2, 2)),
            "rotation" => PlaneProjection3d.Rotation(origin, new(0, 0, 3), new(2, 0, 1)),
            _ => PlaneProjection3d.Perspective(origin, new(0, 0, 1), default),
        };
        return new(source, projection);
    }

    private static async Task CheckSample(ProjectedCurve3d curve, double t, double[] expected)
    {
        var point = curve.Evaluate(t);
        var jet = curve.EvaluateJet(t);
        await Assert.That(curve.DomainStart).IsEqualTo(expected[0]);
        await Assert.That(curve.DomainEnd).IsEqualTo(expected[1]);
        await Close(point.X, point.Y, point.Z, expected, 2);
        await Close(jet.Position.X, jet.Position.Y, jet.Position.Z, expected, 2);
        if (expected.Length == 5)
            return;
        await Close(jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z, expected, 5);
        await Close(jet.SecondDerivative.X, jet.SecondDerivative.Y, jet.SecondDerivative.Z, expected, 8);
    }

    private static async Task Close(double x, double y, double z, double[] expected, int offset)
    {
        await Assert.That(x).IsEqualTo(expected[offset]).Within(1e-13);
        await Assert.That(y).IsEqualTo(expected[offset + 1]).Within(1e-13);
        await Assert.That(z).IsEqualTo(expected[offset + 2]).Within(1e-13);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("projected_curve", "TEDTOOLKIT_PROJECTED_CURVE_REFERENCE");
}
