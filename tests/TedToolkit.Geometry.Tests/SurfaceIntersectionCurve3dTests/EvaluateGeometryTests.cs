namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class EvaluateGeometryTests
{
    /// <summary>Replays SolidCore's line, conic, rational circle, and plane-sphere intersection differential geometry.</summary>
    [Test]
    public async Task Should_match_the_curve_geometric_jets()
    {
        var rust = await SolidCoreReference.ReadObservations("curve_geometry", "TEDTOOLKIT_CURVE_GEOMETRY_SOLIDCORE_REFERENCE");
        await Assert.That(Frame3d.TryCreate(new(1, 2, 3), new(.6, .8, 0), new(-.8, .6, 0), out var frame)).IsTrue();
        var w = Math.Sqrt(.5);
        (string Name, ICurve3d Curve, int Count)[] curves =
        [
            ("circle", new Circle3d(frame, 4), 4),
            ("quarter-circle", new HomogeneousBSplineCurve(2,
                [new(new(2, 0, 0), 1), new(new(2 * w, 2 * w, 0), w), new(new(0, 2, 0), 1)], [0, 0, 0, 1, 1, 1]), 4),
            ("ellipse", new Ellipse3d(frame, 10, 4), 2),
            ("line", new LineSegment3d(default, new(1, 2, 3)), 1),
        ];
        foreach (var item in curves)
            for (var i = 0; i < item.Count; i++)
            {
                var key = $"{item.Name}-{i}";
                var reference = rust[key];
                var jet = item.Curve.EvaluateJet(reference[0], SplineKnotSide.Right);
                await Assert.That(jet.TryGetFrenetFrame(out var differential)).IsTrue().Because(key);
                await AssertGeometry(new(differential.Position, differential.Tangent, differential.CurvatureVector), reference, key);
            }

        var plane = new PlanarSurface3d(new(0, 0, 3), new(1, 0, 0), new(0, 1, 0));
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var leader = new Polyline3d(Enumerable.Range(0, 13)
            .Select(index => new Point3d(4.1 * Math.Cos(index * Math.Tau / 12), 4.1 * Math.Sin(index * Math.Tau / 12), 3.2))
            .ToArray());
        var cut = new SurfaceIntersectionCurve3d(plane, sphere, leader, 1e-6);
        for (var i = 0; i < 4; i++)
        {
            var key = $"intersection-{i}";
            var reference = rust[key];
            var parameter = reference[0];
            await Assert.That(cut.TryEvaluateGeometry(parameter, out var geometry)).IsTrue().Because(key);
            await AssertGeometry(geometry, reference, key);
            await Assert.That(cut.TryEvaluate(parameter, out var witness)).IsTrue();
            await NearPoint(witness.Point, plane.Evaluate(witness.FirstParameters.X, witness.FirstParameters.Y), $"{key} first surface");
            await NearPoint(witness.Point, sphere.Evaluate(witness.SecondParameters.X, witness.SecondParameters.Y), $"{key} second surface");

            var radial = Offset(geometry.Point, new(0, 0, 3));
            await GeometryAssert.Close(Dot(radial, radial), 16, $"{key} circle radius squared");
            await GeometryAssert.Close(Dot(geometry.UnitTangent, radial), 0, $"{key} perpendicular tangent");
            await GeometryAssert.Close(geometry.CurvatureVector.X, -radial.X / 16, $"{key} circle curvature X");
            await GeometryAssert.Close(geometry.CurvatureVector.Y, -radial.Y / 16, $"{key} circle curvature Y");
            await GeometryAssert.Close(geometry.CurvatureVector.Z, 0, $"{key} planar curvature");

            var guide = leader.EvaluateJet(parameter);
            await GeometryAssert.Close(Dot(Offset(geometry.Point, guide.Position), guide.FirstDerivative), 0, $"{key} leader plane");
            var jet = cut.EvaluateJet(parameter);
            await GeometryAssert.Close(Dot(jet.FirstDerivative, guide.FirstDerivative),
                Dot(guide.FirstDerivative, guide.FirstDerivative), $"{key} section velocity");
            await GeometryAssert.Close(Dot(jet.SecondDerivative, guide.FirstDerivative), 0, $"{key} section acceleration");
            await GeometryAssert.Close(Dot(jet.SecondDerivative, radial),
                -Dot(jet.FirstDerivative, jet.FirstDerivative), $"{key} radial acceleration");

        }
    }

    /// <summary>Checks the section curvature of a placed revolution against its known circular cross-section.</summary>
    [Test]
    public async Task Should_recover_the_curvature_of_a_revolved_section()
    {
        var profile = new LineSegment3d(new(3, 0, 0), new(3, 0, 4));
        var cylinder = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1),
            new Transform3d(new(1, 2, 3), new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1)), true);
        var plane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0));
        var leader = new LineSegment3d(new(4.1, 1.5, 5.1), new(4.1, 2.5, 5.1));
        var cut = new SurfaceIntersectionCurve3d(cylinder, plane, leader, 1e-7);
        await Assert.That(cut.TryEvaluateGeometry(.5, out var geometry)).IsTrue();
        await NearPoint(geometry.Point, new(4, 2, 5), "placed cylinder section");
        await GeometryAssert.Close(geometry.CurvatureVector.X, -1d / 3, "placed cylinder curvature");
        await GeometryAssert.Close(geometry.CurvatureVector.Y, 0, "curvature perpendicular to guide");
        await GeometryAssert.Close(geometry.CurvatureVector.Z, 0, "curvature in plane");
    }

    /// <summary>Rejects tangency and intersections of the extensions outside a bounded surface.</summary>
    [Test]
    public async Task Should_reject_tangent_or_out_of_domain_sections()
    {
        var tangentPlane = new PlanarSurface3d(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0));
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var guide = new LineSegment3d(new(-1, 0, 5), new(1, 0, 5));
        var tangent = new SurfaceIntersectionCurve3d(tangentPlane, sphere, guide, 1e-7);
        await Assert.That(tangent.TryEvaluate(.5, out _)).IsFalse();

        var bounded = new BSplineSurface(1, 1,
            [new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var vertical = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var yAxis = new LineSegment3d(default, new(0, 1, 0));
        var extended = new SurfaceIntersectionCurve3d(bounded, vertical, yAxis, 1e-7);
        await Assert.That(extended.TryEvaluate(.5, out _)).IsFalse();
    }

    /// <summary>Point and intrinsic geometry evaluation remain defined when higher guide derivatives exceed double precision.</summary>
    [Test]
    public async Task Should_evaluate_a_section_without_higher_parametric_derivatives()
    {
        var extent = 1e-160;
        var leader = new BSplineCurve(2, [new(0, -1, 0), default, new(0, 2, 0)], [0, 0, 0, extent, extent, extent]);
        var horizontal = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var vertical = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var section = new SurfaceIntersectionCurve3d(horizontal, vertical, leader, 1e-7);
        var parameter = .5 * extent;
        await Assert.That(section.TryEvaluateGeometry(parameter, out var geometry)).IsTrue();
        await NearPoint(geometry.Point, new(0, .25, 0), "short-domain guide point");
        await Assert.That(geometry.UnitTangent).IsEqualTo(new Vector3d(0, 1, 0));
        Func<CurveDerivatives3d> jet = () => section.EvaluateJet(parameter);
        await Assert.That(jet).Throws<ArithmeticException>();
    }

    private static async Task AssertGeometry(SurfaceIntersectionGeometry geometry, double[] reference, string key)
    {
        double[] actual = [geometry.Point.X, geometry.Point.Y, geometry.Point.Z, geometry.UnitTangent.X,
            geometry.UnitTangent.Y, geometry.UnitTangent.Z, geometry.CurvatureVector.X, geometry.CurvatureVector.Y, geometry.CurvatureVector.Z];
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], reference[i + 1], $"{key} geometry component {i}");
    }

    private static async Task NearPoint(Point3d actual, Point3d expected, string detail)
    {
        await GeometryAssert.Close(actual.X, expected.X, $"{detail} X");
        await GeometryAssert.Close(actual.Y, expected.Y, $"{detail} Y");
        await GeometryAssert.Close(actual.Z, expected.Z, $"{detail} Z");
    }

    private static Vector3d Offset(Point3d point, Point3d origin) => new(point.X - origin.X, point.Y - origin.Y, point.Z - origin.Z);

    private static double Dot(Vector3d a, Vector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}
