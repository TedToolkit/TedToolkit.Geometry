namespace TedToolkit.Geometry.Tests;

internal sealed class ProceduralPathSweepTests
{
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly double W = Math.Sqrt(0.5);
    private static readonly BSplineCurve Profile = new(3, [new(0, -.2, .1), new(0, .14, .28),
        new(0, -.08, .47), new(0, .22, .65)], [0, 0, 0, 0, 1, 1, 1, 1], [1, .8, 1.2, 1]);

    [Test]
    [Arguments("arc")]
    [Arguments("line-arc")]
    [Arguments("spatial-arcs")]
    public async Task Should_match_the_pinned_definition_jets_and_nurbs_form(string name)
    {
        var reference = await CurvatureSampleReference.Read();
        var expected = reference["procedural-path-sweep-" + name];
        var path = CreatePath(name);
        var sweep = Create(path);
        await Assert.That(sweep.NurbsForm.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(sweep.NurbsForm.DomainV).IsEqualTo((0d, 1d));
        await Assert.That(sweep.NurbsForm.ControlPointCountU).IsEqualTo(path.ControlPoints.Length);
        await Assert.That(sweep.FormDeviationBound).IsLessThan(1e-9);
        for (var i = 0; i < expected.Length; i += 15)
        {
            var u = expected[i];
            var v = expected[i + 1];
            var nativeBound = expected[i + 2];
            var point = new Point3d(expected[i + 3], expected[i + 4], expected[i + 5]);
            var du = new Vector3d(expected[i + 6], expected[i + 7], expected[i + 8]);
            var dv = new Vector3d(expected[i + 9], expected[i + 10], expected[i + 11]);
            var form = new Point3d(expected[i + 12], expected[i + 13], expected[i + 14]);
            var actual = sweep.EvaluateWithDerivatives(u, v);
            await Assert.That(nativeBound).IsLessThan(1e-6);
            await Assert.That(actual.Point.OffsetFrom(point).Length).IsLessThan(2e-10);
            await Assert.That(actual.DerivativeU.Subtract(du).Length).IsLessThan(2e-9);
            await Assert.That(actual.DerivativeV.Subtract(dv).Length).IsLessThan(2e-10);
            await Assert.That(sweep.NurbsForm.Evaluate(u, v).OffsetFrom(form).Length).IsLessThan(2e-10);
        }
        await CheckFormOnGrid(sweep);
    }

    [Test]
    public async Task Should_keep_the_original_speed_and_domains_of_a_rational_straight_path()
    {
        var path = new BSplineCurve(3, [new(1, 2, 3), new(1.2, 2, 3), new(2.7, 2, 3), new(3, 2, 3)],
            [-2, -2, -2, -2, 4, 4, 4, 4], [2, .4, 3.1, .8]);
        var profile = Profile.Reparameterize(new(2, 7));
        var created = ProceduralPathSweepSurface3d.TryCreate(profile, path, Z, out var surface);
        await Assert.That(created).IsTrue();
        var sweep = surface!;
        await Assert.That(sweep.NurbsForm.DomainU).IsEqualTo((-2d, 4d));
        await Assert.That(sweep.NurbsForm.DomainV).IsEqualTo((2d, 7d));
        var (center, tangent) = path.EvaluateWithDerivative(0.23);
        var (position, dv) = profile.EvaluateWithDerivative(3.7);
        var result = sweep.EvaluateWithDerivatives(0.23, 3.7);
        await Assert.That(result.Point.OffsetFrom(center.Along(position.OffsetFrom(default), 1)).Length).IsLessThan(1e-13);
        await Assert.That(result.DerivativeU.Subtract(tangent).Length).IsLessThan(1e-13);
        await Assert.That(result.DerivativeV.Subtract(dv).Length).IsLessThan(1e-13);
        await CheckFormOnGrid(sweep);
    }

    [Test]
    public async Task Should_use_one_sided_path_partials_at_a_g1_joint()
    {
        var sweep = Create(CreatePath("line-arc"));
        const double u = 0.4;
        const double v = 0.65;
        var left = sweep.EvaluateWithDerivatives(u, v, SplineKnotSide.Left, SplineKnotSide.Right);
        var right = sweep.EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);
        var difference = left.Point.OffsetFrom(right.Point).Length;
        await Assert.That(difference).IsLessThan(1e-13);
        await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsGreaterThan(0.2);
        await Assert.That(left.DerivativeU.Subtract(left.Point.OffsetFrom(sweep.Evaluate(u - 1e-6, v)).Divide(1e-6)).Length)
            .IsLessThan(1e-5);
        await Assert.That(right.DerivativeU.Subtract(sweep.Evaluate(u + 1e-6, v).OffsetFrom(right.Point).Divide(1e-6)).Length)
            .IsLessThan(1e-5);
    }

    [Test]
    public async Task Should_close_the_full_frame_on_a_closed_circle()
    {
        var sweep = Create(new Circle3d(Frame3d.Identity, 3).ToBSplineCurve());
        for (var i = 0; i <= 8; i++)
        {
            var v = i / 8d;
            var start = sweep.EvaluateWithDerivatives(0, v);
            var end = sweep.EvaluateWithDerivatives(1, v);
            await Assert.That(start.Point.OffsetFrom(end.Point).Length).IsLessThan(1e-12);
            await Assert.That(start.DerivativeU.Subtract(end.DerivativeU).Length).IsLessThan(1e-11);
            await Assert.That(start.DerivativeV.Subtract(end.DerivativeV).Length).IsLessThan(1e-12);
        }
        await CheckFormOnGrid(sweep);
    }

    [Test]
    public async Task Should_keep_a_circular_spans_nonuniform_rational_parameterization()
    {
        var canonical = CreatePath("arc");
        var path = new BSplineCurve(2, canonical.ControlPoints, canonical.Knots, [1, 2 * W, 4]);
        var sweep = Create(path);
        var expected = Create(canonical).Evaluate(2d / 3, .75);
        await Assert.That(sweep.Evaluate(.5, .75).OffsetFrom(expected).Length).IsLessThan(1e-13);
        await CheckFormOnGrid(sweep);
    }

    [Test]
    public async Task Should_use_the_exact_form_for_a_placed_follow_wall()
    {
        var path = CreatePath("line-arc");
        var sweep = Create(path);
        var placements = new Transform3d[3];
        var wall = BSplineSurface.CreatePlacedPathFrameSweep(Profile, path, Z, null, 1e-6, placements, out var definition);
        await Assert.That(definition).IsNotNull();
        await Assert.That(wall.ControlPointCountU).IsEqualTo(sweep.NurbsForm.ControlPointCountU);
        await Assert.That(wall.Evaluate(.65, .3).OffsetFrom(sweep.Evaluate(.65, .3)).Length)
            .IsLessThanOrEqualTo(sweep.FormDeviationBound);
        await Assert.That(wall.Evaluate(0, .3).OffsetFrom(placements[0].Transform(Profile.Evaluate(.3))).Length)
            .IsLessThan(1e-13);
        await Assert.That(wall.Evaluate(1, .3).OffsetFrom(placements[2].Transform(Profile.Evaluate(.3))).Length)
            .IsLessThan(1e-13);
    }

    [Test]
    [Arguments("kink")]
    [Arguments("ellipse")]
    [Arguments("backtracking")]
    [Arguments("parallel-normal")]
    public async Task Should_reject_an_unsupported_or_singular_frame(string name)
    {
        var path = name switch
        {
            "kink" => new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .4, 1, 1]),
            "ellipse" => new BSplineCurve(2, [default, new(2, 0, 0), new(2, 1, 0)], [0, 0, 0, 1, 1, 1], [1, W, 1]),
            "backtracking" => new BSplineCurve(2, [default, new(2, 0, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]),
            "parallel-normal" => CreatePath("arc"),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var normal = name == "parallel-normal" ? new Vector3d(1, 0, 0) : Z;
        var created = ProceduralPathSweepSurface3d.TryCreate(Profile, path, normal, out var surface);
        await Assert.That(created).IsFalse();
        await Assert.That(surface).IsNull();
    }

    private static BSplineCurve CreatePath(string name) => name switch
    {
        "arc" => new(2, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1], [1, W, 1]),
        "line-arc" => new(2, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(3, 1, 0)],
            [0, 0, 0, .4, .4, 1, 1, 1], [1, 1, 1, W, 1]),
        "spatial-arcs" => new(2, [default, new(1, 0, 0), new(1, 1, 0), new(1, 2, 0), new(1, 2, 1)],
            [0, 0, 0, .4, .4, 1, 1, 1], [1, W, 1, W, 1]),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static ProceduralPathSweepSurface3d Create(BSplineCurve path) =>
        ProceduralPathSweepSurface3d.TryCreate(Profile, path, Z, out var surface) ? surface :
            throw new InvalidOperationException("The fixture should define a regular path sweep.");

    private static async Task CheckFormOnGrid(ProceduralPathSweepSurface3d sweep)
    {
        var largest = 0d;
        var (u0, u1) = sweep.NurbsForm.DomainU;
        var (v0, v1) = sweep.NurbsForm.DomainV;
        for (var i = 0; i <= 40; i++)
        for (var j = 0; j <= 20; j++)
        {
            var u = u0 + (u1 - u0) * (i / 40d);
            var v = v0 + (v1 - v0) * (j / 20d);
            largest = Math.Max(largest, sweep.Evaluate(u, v).OffsetFrom(sweep.NurbsForm.Evaluate(u, v)).Length);
        }
        await Assert.That(largest).IsLessThanOrEqualTo(sweep.FormDeviationBound);
    }
}
