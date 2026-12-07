using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class GeometryLabelTests
{
    private static readonly FrameRecord Frame = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord ConicFrame = new(new(1, -2, 3), new(0, 1, 0), new(0, 0, 1));
    private static readonly CircleRecord Circle = new(ConicFrame.Origin, ConicFrame.XAxis, ConicFrame.YAxis, 2.5);
    private static readonly EllipseRecord Ellipse = new(ConicFrame.Origin, ConicFrame.XAxis, ConicFrame.YAxis, 3, 1.5);
    private static readonly PolylineRecord Polyline = new([new(1, 0, 0), new(1, 2, 1), new(1, 3, 3)]);
    private static readonly PlaneThroughPointsRecord Plane = new(default, new(1, 0, 0), new(0, 0, 1));
    private static readonly CylinderSurfaceRecord Cylinder = new(Frame, 2);
    private static readonly ConeSurfaceRecord Cone = new(Frame, 2.5, .24);
    private static readonly ConeSurfaceRecord Narrow = new(Frame, 2.5, 1e-13);
    private static readonly SphereSurfaceRecord Sphere = new(Frame, 2);
    private static readonly TorusSurfaceRecord Torus = new(Frame, 4, .5, 0);
    private static readonly TorusSurfaceRecord Spindle = new(Frame, 1, 2, 0);
    private static readonly BallPatchSurfaceRecord Ball = new(new(3, 3, 3), 2);

    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("negative-cone")]
    [Arguments("narrow-cone")]
    [Arguments("zero-cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("spindle")]
    [Arguments("ball")]
    [Arguments("spline")]
    [Arguments("placed-profile-first")]
    [Arguments("placed-angle-first")]
    [Arguments("placed-ellipse")]
    public async Task Should_read_the_natural_ranges_of_a_surface_label(string name)
    {
        SurfaceRecord label = name switch
        {
            "plane" => Plane,
            "cylinder" => Cylinder,
            "cone" => Cone,
            "negative-cone" => Cone with { HalfAngleRadians = -.24 },
            "narrow-cone" => Narrow,
            "zero-cone" => Cone with { HalfAngleRadians = 0 },
            "sphere" => Sphere,
            "torus" => Torus,
            "spindle" => Spindle,
            "ball" => Ball,
            "spline" => new SplineSurfaceRecord(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
                [0, 2, 5, 7], [-5, -3, 4, 6], []),
            "placed-profile-first" => Place(Polyline, profileFirst: true),
            "placed-angle-first" => Place(Polyline, profileFirst: false),
            _ => Place(Ellipse, profileFirst: false),
        };
        var domain = SurfaceOperations.GetNaturalDomain(label);
        await Assert.That(domain.HasValue).IsTrue();
        var (u, v) = domain.GetValueOrDefault();
        var row = (await ReadReference())[$"domain-{name}"];
        await CheckRange(u, row, 0);
        await CheckRange(v, row, 5);
        if (name is "placed-profile-first" or "placed-angle-first")
        {
            var surface = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(label);
            var profileFirst = name == "placed-profile-first";
            var sample = profileFirst ? surface.EvaluateWithDerivatives(1.5, Math.PI / 2) :
                surface.EvaluateWithDerivatives(Math.PI / 2, 1.5);
            var native = (await ReadReference())[$"placed-point-{name}"];
            var expectedPoint = new Point3d(native[0], native[1], native[2]);
            await Assert.That(sample.Point.OffsetFrom(expectedPoint).Length).IsEqualTo(0).Within(1e-12);
            await Assert.That(sample.DerivativeU.Subtract(new(native[3], native[4], native[5])).Length).IsEqualTo(0).Within(1e-12);
            await Assert.That(sample.DerivativeV.Subtract(new(native[6], native[7], native[8])).Length).IsEqualTo(0).Within(1e-12);

            var rectangle = profileFirst ? new Bounds2d(.5, 0, 1.5, Math.PI / 2) : new Bounds2d(0, .5, Math.PI / 2, 1.5);
            var (spline, modeled) = surface.ToHomogeneousSplineForm(rectangle);
            await Assert.That(spline.Evaluate(modeled.Max.X, modeled.Max.Y).OffsetFrom(expectedPoint).Length).IsEqualTo(0).Within(1e-12);
            var copied = (PlacedRevolutionSurfaceRecord)SurfaceConverter.ToRecord(surface);
            await Assert.That(((PolylineRecord)copied.Profile).Points.SequenceEqual(Polyline.Points)).IsTrue();
            var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
            var form = (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreatePlanePatch(Frame3d.Identity, new(0, 0, 1, 1)));
            var labeled = sheet with { Faces = [sheet.Faces[0] with { Plane = null, Surface = form, SurfaceLabel = copied }] };
            labeled.ValidateStructure();
        }

        static PlacedRevolutionSurfaceRecord Place(CurveRecord profile, bool profileFirst) =>
            new(profile, default, new(0, 0, 1), [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], profileFirst);
    }

    [Test]
    [Arguments("line")]
    [Arguments("circle")]
    [Arguments("polyline")]
    [Arguments("intersection")]
    public async Task Should_read_a_curves_own_parameter_range(string name)
    {
        Polyline3d leader = new([new(1, 0, 0), new(1, 2, 1), new(1, 3, 3)]);
        ICurve3d curve = name switch
        {
            "line" => new Line3d(default, new(1, 0, 0)),
            "circle" => new Circle3d(default, 2.5),
            "polyline" => leader,
            _ => new SurfaceIntersectionCurve3d(new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1)),
                new CylinderSurface3d(default, 2), leader, 1e-6),
        };
        await CheckRange(GeometryLabelQueries.GetCurveDomain(curve), (await ReadReference())[$"curve-{name}"], 0);
    }

    [Test]
    [Arguments("circle-seam")]
    [Arguments("ellipse-seam")]
    [Arguments("full-turn")]
    [Arguments("native-chart")]
    [Arguments("zero-weight")]
    public async Task Should_read_an_edges_interval_in_its_circle_or_ellipse_label(string name)
    {
        var form = name switch
        {
            "circle-seam" => new SplineCurveRecord(1, [Point(325, 2.5, 2.5), Point(43, 2.5, 2.5)], [2, 2, 5, 5], []),
            "ellipse-seam" => new SplineCurveRecord(1, [Point(305, 3, 1.5), Point(81, 3, 1.5)], [2, 2, 5, 5], []),
            "full-turn" => new SplineCurveRecord(1, [Point(73, 2.5, 2.5), Point(253, 2.5, 2.5), Point(73, 2.5, 2.5)],
                [2, 2, 3, 5, 5], []),
            "zero-weight" => (CurveRecord)new HomogeneousSplineCurveRecord(1, [new(new(1, 0, 0), 0), new(new(2, 0, 0), 0)],
                [2, 2, 5, 5]),
            _ => Circle,
        };
        var edge = name == "native-chart" ? new EdgeRecord(form, -.4, 3, 0, 1, false, null) :
            new EdgeRecord(form, 2, 5, 0, 1, false, null) { CurveLabel = name is "ellipse-seam" or "zero-weight" ? Ellipse : Circle };
        var interval = BrepOperations.GetEdgeLabelInterval(edge);
        var row = (await ReadReference())[$"edge-{name}"];
        await Assert.That(interval.HasValue).IsEqualTo(row[0] != 0);
        if (interval is { } range)
        {
            await Assert.That(range.Min).IsEqualTo(row[1]).Within(5e-13);
            await Assert.That(range.Max).IsEqualTo(row[2]).Within(5e-13);
        }
        if (name == "full-turn")
            await Assert.That(interval.GetValueOrDefault().Length).IsEqualTo(Math.Tau).Within(5e-13);

        static Coordinate3 Point(double degrees, double rx, double ry)
        {
            var (s, c) = Math.SinCos(degrees * (Math.PI / 180));
            return new(1, -2 + rx * c, 3 + ry * s);
        }
    }

    [Test]
    [Arguments("cylinder-out")]
    [Arguments("cylinder-in")]
    [Arguments("cone-out")]
    [Arguments("narrow-in")]
    [Arguments("sphere-in")]
    [Arguments("ball-out")]
    [Arguments("torus-inner")]
    [Arguments("torus-axis")]
    [Arguments("spindle-out")]
    [Arguments("plane-label")]
    [Arguments("zero-normal")]
    [Arguments("no-form")]
    public async Task Should_compare_the_face_forms_normal_with_the_label(string name)
    {
        var radialPoint = new Point3d(2, 0, 0);
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var (surface, p, du, dv) = name switch
        {
            "cylinder-in" => ((SurfaceRecord)Cylinder, radialPoint, z, y),
            "cone-out" => (Cone, new Point3d(2.5, 0, 0), y, z),
            "narrow-in" => (Narrow, new Point3d(2.5, 0, 0), z, y),
            "sphere-in" => (Sphere, new Point3d(0, 0, 2), y, x),
            "ball-out" => (Ball, new Point3d(3, 3, 5), x, y),
            "torus-inner" => (Torus, new Point3d(3.5, 0, 0), y, z),
            "torus-axis" => (Torus, default, y, z),
            "spindle-out" => (Spindle, new Point3d(3, 0, 0), y, z),
            "plane-label" => (Plane, radialPoint, y, z),
            "zero-normal" => (Cylinder, radialPoint, y, y),
            _ => (Cylinder, radialPoint, y, z),
        };
        var form = name == "no-form" ? null : new SplineSurfaceRecord(1, 1,
            [At(-.5, -.5), At(-.5, .5), At(.5, -.5), At(.5, .5)], [0, 0, 1, 1], [0, 0, 1, 1], []);
        var face = new FaceRecord(form, [], false, null) { SurfaceLabel = surface, ModeledDomain = new(0, 0, 1, 1) };
        var row = (await ReadReference())[$"turn-{name}"];
        bool? expected = row[0] < 0 ? null : row[0] != 0;
        await Assert.That(BrepOperations.GetFaceFormTurn(face)).IsEqualTo(expected);
        await Assert.That(BrepOperations.GetFaceFormTurn(face with { FirstSideIsReversed = true })).IsEqualTo(expected);

        Coordinate3 At(double u, double v)
        {
            var point = p.Along(du, u).Along(dv, v);
            return new(point.X, point.Y, point.Z);
        }
    }

    private static async Task CheckRange(NaturalParameterRange range, double[] row, int offset)
    {
        var expectedMin = ReadBound(row[offset + 1], row[offset + 2]);
        var expectedMax = ReadBound(row[offset + 3], row[offset + 4]);
        var relativeTolerance = 1e-13 * Math.Max(1, Math.Abs(row[offset + 2]) + Math.Abs(row[offset + 4]));
        await Assert.That(range.Period.HasValue).IsEqualTo(row[offset] != 0);
        if (double.IsFinite(expectedMin))
            await Assert.That(range.Minimum).IsEqualTo(expectedMin).Within(relativeTolerance);
        else
            await Assert.That(range.Minimum).IsEqualTo(expectedMin);
        if (double.IsFinite(expectedMax))
            await Assert.That(range.Maximum).IsEqualTo(expectedMax).Within(relativeTolerance);
        else
            await Assert.That(range.Maximum).IsEqualTo(expectedMax);
        if (range.Period is { } period)
            await Assert.That(period).IsEqualTo(Math.Tau);

        static double ReadBound(double kind, double value) => kind < 0 ? double.NegativeInfinity : kind > 0 ? double.PositiveInfinity : value;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("geometry_labels", "TEDTOOLKIT_GEOMETRY_LABELS_REFERENCE");
}
