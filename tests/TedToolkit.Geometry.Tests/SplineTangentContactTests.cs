namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Full = new(0, 0, 1, 1);

    [Test]
    [Arguments("saddle", "saddle", 0d, 0d, false, .53, .46, .49, .51)]
    [Arguments("opposite-normal", "saddle", 0d, 0d, true, .53, .46, .49, .51)]
    [Arguments("translated", "saddle", 1e6, 0d, false, .53, .46, .49, .51)]
    [Arguments("near-miss", "saddle", 0d, 1e-9, false, .5, .5, .5, .5)]
    [Arguments("parallel-miss", "plane", 0d, 1e-9, false, .5, .5, .5, .5)]
    [Arguments("tangent-line", "parabola", 0d, 0d, false, .54, .37, .49, .37)]
    [Arguments("transverse", "transverse", 0d, 0d, false, .5, .5, .5, .5)]
    public async Task Should_match_pinned_contact_refinement_and_meeting_decision(string name, string kind, double translation,
        double height, bool reverse, double u, double v, double s, double t)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", translation, 0, reverse: false);
        var second = Patch(kind, translation, height, reverse);

        var accepted = SurfaceIntersections.TryRefineSplineTangentContact(first, second, new(u, v), new(s, t), out var result, Tolerance);

        await Assert.That(accepted).IsEqualTo(native[0] == 1);
        if (!accepted)
            return;
        var node = result.Sample;
        var a = first.Evaluate(node.FirstParameters.X, node.FirstParameters.Y);
        var b = second.Evaluate(node.SecondParameters.X, node.SecondParameters.Y);
        var spatialTolerance = translation == 0 ? 1e-13 : 4e-10;
        var uvTolerance = translation == 0 ? 1e-13 : 4e-10;
        await Assert.That(node.Point.OffsetFrom(new(native[1], native[2], native[3])).Length).IsLessThanOrEqualTo(spatialTolerance);
        await Assert.That(node.FirstParameters.DistanceTo(new(native[4], native[5]))).IsLessThanOrEqualTo(uvTolerance);
        await Assert.That(node.SecondParameters.DistanceTo(new(native[6], native[7]))).IsLessThanOrEqualTo(uvTolerance);
        await Assert.That(result.SurfaceGap).IsEqualTo(native[8]).Within(spatialTolerance);
        await Assert.That(result.SurfaceGap).IsEqualTo(a.OffsetFrom(b).Length).Within(spatialTolerance);
        var midpoint = new Point3d(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5), double.Lerp(a.Z, b.Z, .5));
        await Assert.That(node.Point.OffsetFrom(midpoint).Length).IsLessThanOrEqualTo(spatialTolerance);
    }

    [Test]
    [Arguments("crossing-junction", 0d)]
    [Arguments("separated-branches", 1e-9)]
    public async Task Should_report_a_node_only_where_the_crossing_branches_meet(string name, double height)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", 0, 0, reverse: false);
        var second = Patch("saddle", 0, height, reverse: false);

        var result = SurfaceIntersections.IntersectSplines(first, Full, second, Full, Tolerance);

        await Assert.That(result.Junctions.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        if (native[0] == 1)
        {
            var junction = result.Junctions[0];
            await Assert.That(junction.Point.OffsetFrom(default).Length).IsLessThanOrEqualTo(1e-12);
            var incident = result.Curves.ToArray().Count(c =>
                c.Curve.Evaluate(c.Curve.DomainStart).OffsetFrom(junction.Point).Length <= 1e-12 ||
                c.Curve.Evaluate(c.Curve.DomainEnd).OffsetFrom(junction.Point).Length <= 1e-12);
            await Assert.That(incident).IsEqualTo(4);
        }
    }

    [Test]
    public async Task Should_distinguish_cancellation_and_invalid_seed_from_no_contact()
    {
        var plane = Patch("plane", 0, 0, reverse: false);
        var saddle = Patch("saddle", 0, 0, reverse: false);
        await Assert.That(() => SurfaceIntersections.TryRefineSplineTangentContact(plane, saddle, new(.5, .5), new(.5, .5),
            out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => SurfaceIntersections.TryRefineSplineTangentContact(plane, saddle, new(.5, .5), new(.5, 1.1),
            out _)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_use_the_left_normal_at_an_interior_crease()
    {
        var first = Patch("plane", 0, 0, reverse: false);
        var second = new BSplineSurface(1, 1,
            [new(-1, -1, 0), new(-1, 1, 0), new(0, -1, 0), new(0, 1, 0), new(1, -1, .5), new(1, 1, .5)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var crease = new Point2d(.5, .5);
        await Assert.That(second.TryEvaluateNormal(crease.X, crease.Y, out var right, SplineKnotSide.Right)).IsTrue();
        await Assert.That(Math.Abs(right.X)).IsGreaterThan(.4);
        await Assert.That(SurfaceIntersections.TryRefineSplineTangentContact(first, second, crease, crease, out var contact)).IsTrue();
        await Assert.That(contact.Sample.SecondParameters).IsEqualTo(crease);
        await Assert.That(contact.SurfaceGap).IsEqualTo(0d);
    }

    private static BSplineSurface Patch(string kind, double translation, double height, bool reverse)
    {
        if (kind == "ring")
        {
            double[] square = [1, 0, -1d / 3, 0, 1];
            double[] fourth = [1, -1, 1, -1, 1];
            double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
            var controls = new Point3d[25];
            for (var i = 0; i < 5; i++)
            for (var j = 0; j < 5; j++)
                controls[5 * i + j] = new(i / 2d - 1, j / 2d - 1,
                    fourth[i] + fourth[j] + 2 * square[i] * square[j] - .5 * (square[i] + square[j]) + .0625);
            return new(4, 4, controls, knots, knots, Enumerable.Repeat(1d, 25).ToArray());
        }
        var controlPoints = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var x = reverse ? 1 - i : i - 1;
            var y = j - 1;
            var z = kind switch
            {
                "saddle" => x * y,
                "shallow-saddle" => .05 * x * y,
                "dual-saddle" => ((i == 1 ? -1d : 1d) + .0625 * x - .21875) * y,
                "parabola" => i == 1 ? -1d : 1d,
                "transverse" => .5 * x,
                _ => 0d,
            };
            var u = kind == "collapsed" ? x * (y + 1d) / 2 : x;
            controlPoints[3 * i + j] = new(u + translation, y + translation, z + height);
        }
        return new(2, 2, controlPoints, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], [1, 1, 1, 1, 1, 1, 1, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadObservations() =>
        SolidCoreReference.ReadObservations("spline_tangent_contacts", "TEDTOOLKIT_SPLINE_TANGENT_CONTACTS_REFERENCE");
}
