namespace TedToolkit.Geometry.Tests;

internal sealed class SplineImplicitFieldTests
{
    [Test]
    [Arguments("field-plane")]
    [Arguments("field-cylinder")]
    [Arguments("field-sphere")]
    [Arguments("field-tangent")]
    [Arguments("field-cone")]
    [Arguments("field-torus")]
    [Arguments("field-apart")]
    [Arguments("field-zero")]
    public async Task Should_match_the_fixed_version_implicit_equations_and_hull_relations(string name)
    {
        var expected = (await ReadObservations())[name];
        var (piece, support) = Input(name);
        await Assert.That(piece.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.Domain).IsEqualTo(new Bounds2d(-2, 2, 3, 5));
        await Assert.That(field.Relation).IsEqualTo((SplineImplicitFieldRelation)expected[2]);
        var polynomial = field.Polynomial;
        await Assert.That(polynomial.DegreeU).IsEqualTo((int)expected[0]);
        await Assert.That(polynomial.DegreeV).IsEqualTo((int)expected[1]);
        var coefficients = polynomial.Coefficients.ToArray();
        await Assert.That(coefficients.Length).IsEqualTo(expected.Length - 3);
        for (var i = 0; i < coefficients.Length; i++)
            await Assert.That(coefficients[i]).IsEqualTo(expected[i + 3]).Within(3e-14);
    }

    [Test]
    [Arguments("sweep-interior")]
    [Arguments("sweep-two")]
    [Arguments("sweep-v")]
    [Arguments("sweep-low")]
    [Arguments("sweep-high")]
    [Arguments("sweep-high-next")]
    [Arguments("sweep-apart")]
    [Arguments("sweep-critical")]
    public async Task Should_match_the_original_monotone_sweep_and_edge_ownership(string name)
    {
        var expected = (await ReadObservations())[name];
        var (piece, support) = Input(name);
        await Assert.That(piece.TryComposeImplicitField(support, out var field)).IsTrue();
        await Assert.That(field!.TryGetMonotoneSections(out var branches)).IsEqualTo(expected[0] == 1);
        await Assert.That(branches.Length).IsEqualTo((int)expected[1]);
        double[] fractions = [0, .29, .73, 1];
        for (var i = 0; i < branches.Length; i++)
        {
            var section = branches[i];
            var offset = 2 + 9 * i;
            await Assert.That(section.SweepAxis).IsEqualTo((SurfaceParameterAxis)expected[offset]);
            for (var j = 0; j < fractions.Length; j++)
            {
                var uv = section.Evaluate(section.SweepInterval.Evaluate(fractions[j]));
                await Assert.That(uv.X).IsEqualTo(expected[offset + 1 + 2 * j]).Within(2e-12);
                await Assert.That(uv.Y).IsEqualTo(expected[offset + 2 + 2 * j]).Within(2e-12);
            }
            for (var j = 0; j <= 32; j++)
            {
                var uv = section.Evaluate(section.SweepInterval.Evaluate(j / 32d));
                var point = piece.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.Z).IsEqualTo(0).Within(4e-13);
            }
        }
    }

    [Test]
    public async Task Should_compose_with_large_radii_and_equivalent_weight_scales()
    {
        var huge = 1e175;
        var sphere = new SphereSurface3d(Frame3d.Identity, huge);
        var (template, _) = Input("field-tangent");
        var points = template.Surface.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = new Point3d(huge * points[i].X, huge * points[i].Y, huge * points[i].Z);
        double[] uniform = [1e150, 1e150, 1e150, 1e150];
        var enormous = new SplineIntersectionBezierPiece(new BSplineSurface(1, 1, points,
            template.Surface.KnotsU, template.Surface.KnotsV, uniform), false, false);

        await Assert.That(template.TryComposeImplicitField(new SphereSurface3d(Frame3d.Identity, 1), out var unit)).IsTrue();
        await Assert.That(enormous.TryComposeImplicitField(sphere, out var field)).IsTrue();
        var expected = unit!.Polynomial.Coefficients.ToArray();
        var actual = field!.Polynomial.Coefficients.ToArray();
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-14);
        await Assert.That(enormous.TryComposeImplicitField(template.Surface, out _)).IsFalse();
    }

    [Test]
    [Arguments("foot-plane")]
    [Arguments("foot-cylinder-axis")]
    [Arguments("foot-sphere-origin")]
    [Arguments("foot-sphere")]
    [Arguments("foot-cone")]
    [Arguments("foot-apex")]
    [Arguments("foot-torus")]
    public async Task Should_match_fixed_version_untrimmed_feet_including_degenerate_queries(string name)
    {
        var expected = (await ReadObservations())[name];
        var identity = Frame3d.Identity;
        var placed = PlacedFrame();
        (ISurface3d, Point3d) input = name switch
        {
            "foot-plane" => (Plane(placed), placed.ToWorld(new Point3d(.2, -.6, .7))),
            "foot-cylinder-axis" => (new CylinderSurface3d(identity, 1), new(0, 0, .7)),
            "foot-sphere-origin" => (new SphereSurface3d(identity, 1), default),
            "foot-sphere" => (new SphereSurface3d(identity, 1), new(-1.2, .6, .8)),
            "foot-cone" => (new ConeSurface3d(placed, .4, .35), placed.ToWorld(new Point3d(.7, -.2, 1.1))),
            "foot-apex" => (new ConeSurface3d(placed, .4, .35), placed.ToWorld(new Point3d(.05, .02, -4))),
            "foot-torus" => (new TorusSurface3d(identity, 1.4, .45), new(1.4, 0, 0)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        await Assert.That(SurfaceIntersections.TryGetImplicitSurfaceFoot(input.Item1, input.Item2, out var foot)).IsTrue();
        await Assert.That(foot.OffsetFrom(new(expected[0], expected[1], expected[2])).Length).IsLessThanOrEqualTo(2e-14);
    }

    [Test]
    public async Task Should_find_the_nearer_spindle_meridian_and_use_the_signed_cone_nappe()
    {
        var spindle = new ToroidalSurface3d(Frame3d.Identity, -.4, 1);
        var off = new Point3d(.5, 0, 0);
        await Assert.That(SurfaceIntersections.TryGetImplicitSurfaceFoot(spindle, off, out var foot)).IsTrue();
        await Assert.That(foot).IsEqualTo(new Point3d(.6, 0, 0));

        var down = new ConeSurface3d(Frame3d.Identity, 1, -Math.PI / 4);
        await Assert.That(SurfaceIntersections.TryGetImplicitSurfaceFoot(down, new(0, 0, 2), out var apex)).IsTrue();
        await Assert.That(apex.OffsetFrom(new(0, 0, 1)).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That(SurfaceIntersections.TryGetImplicitSurfaceFoot(down, new(2, 0, -.5), out var flank)).IsTrue();
        await Assert.That(flank.X).IsEqualTo(1.75).Within(1e-14);
        await Assert.That(flank.Z).IsEqualTo(-.75).Within(1e-14);
    }

    private static (SplineIntersectionBezierPiece Piece, ISurface3d Support) Input(string name)
    {
        var identity = Frame3d.Identity;
        var placed = PlacedFrame();
        return name switch
        {
            "field-plane" => (Piece(1, 1, [new(-1, -1, -.5), new(-1, 1, .5), new(1, -1, -.2), new(1, 1, .8)],
                [1, 2, 1.5, .75], placed), Plane(placed)),
            "field-cylinder" => (Piece(2, 1, [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)],
                [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1], identity), new CylinderSurface3d(identity, 1)),
            "field-sphere" => (Level(.3, .8), new SphereSurface3d(identity, 1)),
            "field-tangent" or "sweep-critical" => (Level(1, .8), new SphereSurface3d(identity, 1)),
            "field-cone" => (Piece(1, 1, [new(-1, -.3, -.5), new(-.9, .4, .2), new(.8, -.3, .6), new(.8, .4, 1)],
                [1, .7, 1.4, .8], placed), new ConeSurface3d(placed, .4, .35)),
            "field-torus" => (Level(.1, 2), new TorusSurface3d(identity, 1.4, .45)),
            "field-apart" or "sweep-apart" => (Level(2.5, .5), new SphereSurface3d(identity, 1)),
            "field-zero" => (Piece(1, 1, new Point3d[4], [], placed), Plane(placed)),
            "sweep-interior" => (Graph([.2, .4, .7]), Plane(identity)),
            "sweep-two" => (Graph([.2, 2.2, .2]), Plane(identity)),
            "sweep-v" => (Graph([.2, 2.2, .2], transpose: true), Plane(identity)),
            "sweep-low" => (Graph([0, 0]), Plane(identity)),
            "sweep-high" => (Graph([1, 1]), Plane(identity)),
            "sweep-high-next" => (Graph([1, 1], next: true), Plane(identity)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static Frame3d PlacedFrame() =>
        Frame3d.TryCreateFromStep(new(1, -2, 3), new(1, 0, 0), new(0, 1, 0), out var frame)
            ? frame : throw new InvalidOperationException("The test frame is invalid.");

    private static PlanarSurface3d Plane(Frame3d frame) =>
        new(frame.Origin, frame.XAxis.Scale(2), frame.YAxis.Add(frame.XAxis.Scale(.2)));

    private static SplineIntersectionBezierPiece Level(double z, double width) =>
        Piece(1, 1, [new(-width, -width, z), new(-width, width, z), new(width, -width, z), new(width, width, z)], [], Frame3d.Identity);

    private static SplineIntersectionBezierPiece Graph(double[] heights, bool transpose = false, bool next = false)
    {
        var u = transpose ? 2 : heights.Length;
        var v = transpose ? heights.Length : 2;
        var controls = new Point3d[u * v];
        for (var i = 0; i < u; i++)
        for (var j = 0; j < v; j++)
            controls[i * v + j] = new(i / (u - 1d), j / (v - 1d), transpose ? i - heights[j] : j - heights[i]);
        return Piece(u - 1, v - 1, controls, [], Frame3d.Identity) with { ContinuesAfterV = next };
    }

    private static SplineIntersectionBezierPiece Piece(int u, int v, Point3d[] points, double[] weights, Frame3d frame) =>
        new(new BSplineSurface(u, v, Array.ConvertAll(points, p => frame.ToWorld(p)),
            Knots(u, -2, 3), Knots(v, 2, 5), weights), false, false);

    private static double[] Knots(int degree, double lower, double upper) =>
        [.. Enumerable.Repeat(lower, degree + 1), .. Enumerable.Repeat(upper, degree + 1)];

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadObservations() =>
        SolidCoreReference.ReadObservations("spline_implicit_field", "TEDTOOLKIT_SPLINE_IMPLICIT_FIELD_SOLIDCORE_REFERENCE");
}
