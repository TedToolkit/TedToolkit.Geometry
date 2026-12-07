using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepUvEdgeTests
{
    [Test]
    public async Task Should_match_a_resolved_planar_support_and_the_spatial_fallback()
    {
        var row = (await CurvatureSampleReference.Read())["polygon-uv-edge-plane"];
        var plane = new PlanarSurface3d(default, new(.25, 0, 0), new(0, 1, 0));
        var domain = new Bounds2d(0, 0, 1, 1);
        Point3d[] ends = [new(1, 0, 0), new(0, 1, 0)];
        for (var i = 0; i < ends.Length; i++)
        {
            var body = Edge(default, ends[i]);
            await Assert.That(body.IsEdgeUseDegenerate(0, .5)).IsEqualTo(row[3 * i] == 1);
            await Assert.That(body.IsUvEdgeUseDegenerate(0, plane, domain, .5)).IsEqualTo(row[3 * i + 1] == 1);
            await Assert.That(body.IsEdgeUseDegenerate(0, .5)).IsEqualTo(row[3 * i + 2] == 1);
        }

        var padded = Edge(default, ends[0]).WithEdgeUseTolerances([.125, 0, 0]);
        await Assert.That(padded.IsUvEdgeUseDegenerate(0, plane, domain)).IsTrue();
        await Assert.That(padded.IsUvEdgeUseDegenerate(0, plane, domain, Math.BitDecrement(.25))).IsFalse();
    }

    [Test]
    public async Task Should_match_spherical_edges_at_the_natural_domain_boundaries()
    {
        var row = (await CurvatureSampleReference.Read())["polygon-uv-edge-sphere"];
        var domain = new Bounds2d(0, 0, 1, 1);
        (double U0, double V0, double U1, double V1)[] cases =
        [
            (0, 1, 1, 1), (1, 0, 0, 0), (0, .5, 1, .5), (0, .999, 1, .999),
            (.125, 1, .375, 1), (0, .5, .25, .5), (0, .25, 0, .75),
        ];
        var unitSphere = new SphereSurface3d(Frame3d.Identity, 2);
        var normalized = new NormalizedSphere(unitSphere);
        for (var i = 0; i < cases.Length; i++)
        {
            var (u0, v0, u1, v1) = cases[i];
            var body = Edge(new(u0, v0, 0), new(u1, v1, 0));
            await Assert.That(body.IsUvEdgeUseDegenerate(0, normalized, domain, 1e-8)).IsEqualTo(row[i] == 1);
        }

        var radians = new Bounds2d(0, -Math.PI / 2, Math.Tau, Math.PI / 2);
        await Assert.That(Edge(new(0, Math.PI / 2, 0), new(Math.Tau, Math.PI / 2, 0))
            .IsUvEdgeUseDegenerate(0, unitSphere, radians, 1e-8)).IsTrue();
        await Assert.That(Edge(default, new(Math.Tau, 0, 0)).IsUvEdgeUseDegenerate(0, unitSphere, radians, 1e-8)).IsFalse();
    }

    [Test]
    public async Task Should_check_both_parameter_directions_and_preserve_the_native_seam_midpoint_rule()
    {
        var row = (await CurvatureSampleReference.Read())["polygon-uv-edge-spline"];
        var domain = new Bounds2d(0, 0, 1, 1);
        (double U0, double V0, double U1, double V1, double Offset)[] cases =
        [
            (0, 0, 1, 0, 2), (1, 1, 0, 1, 2), (0, .5, 1, .5, 2),
            (0, .5, 1, .5, .5), (.25, 0, .75, 0, 2), (0, .5, .5, .5, 2),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (u0, v0, u1, v1, offset) = cases[i];
            var uSeam = new BSplineSurface(2, 1, [new(offset, 0, 0), new(offset, 1, 0), new(offset, 0, 0),
                    new(offset + 2, 1, 0), new(offset, 0, 0), new(offset, 1, 0)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
            var vSeam = new BSplineSurface(1, 2, [new(offset, 0, 0), new(offset, 0, 0), new(offset, 0, 0),
                    new(offset, 1, 0), new(offset + 2, 1, 0), new(offset, 1, 0)], [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);
            await Assert.That(Edge(new(u0, v0, 0), new(u1, v1, 0)).IsUvEdgeUseDegenerate(0, uSeam, domain, 1e-8))
                .IsEqualTo(row[i * 2] == 1);
            await Assert.That(Edge(new(v0, u0, 0), new(v1, u1, 0)).IsUvEdgeUseDegenerate(0, vSeam, domain, 1e-8))
                .IsEqualTo(row[i * 2 + 1] == 1);
        }
    }

    [Test]
    public async Task Should_validate_the_uv_encoding_and_query_controls()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var domain = new Bounds2d(0, 0, 1, 1);
        var parameterEdge = Edge(default, new(1, 0, 0));
        var spatialEdge = Edge(default, new(1, 0, 1));
        Action invalidVertex = () => spatialEdge.IsUvEdgeUseDegenerate(0, plane, domain);
        Action invalidSupport = () => parameterEdge.IsUvEdgeUseDegenerate(0, null!, domain);
        Action invalidDomain = () => parameterEdge.IsUvEdgeUseDegenerate(0, plane, Bounds2d.Empty);
        Action invalidTolerance = () => parameterEdge.IsUvEdgeUseDegenerate(0, plane, domain, parameterTolerance: 0);
        await Assert.That(invalidVertex).Throws<ArgumentException>();
        await Assert.That(invalidSupport).Throws<ArgumentNullException>();
        await Assert.That(invalidDomain).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidTolerance).Throws<ArgumentOutOfRangeException>();
    }

    private static PolygonBrep Edge(Point3d start, Point3d end) => new([start, end, new(1, 1, 0)], [new([[0, 1, 2]])]);

    private sealed class NormalizedSphere(SphereSurface3d support) : ISurface3d
    {
        public Point3d Evaluate(double u, double v) => support.Evaluate(u * Math.Tau, (v - .5) * Math.PI);

        public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v)
        {
            var (point, du, dv) = support.EvaluateWithDerivatives(u * Math.Tau, (v - .5) * Math.PI);
            return (point, du.Scale(Math.Tau), dv.Scale(Math.PI));
        }
    }
}
