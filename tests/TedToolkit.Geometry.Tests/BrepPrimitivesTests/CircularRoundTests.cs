using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CircularRoundTests
{
    [Test]
    [Arguments("rim")]
    [Arguments("local-spindle")]
    [Arguments("cone-plane")]
    [Arguments("sphere-plane-reversed")]
    [Arguments("sphere-sphere")]
    [Arguments("sphere-cylinder-upper")]
    [Arguments("sphere-cylinder-lower")]
    [Arguments("torus-plane-inner")]
    [Arguments("torus-plane-outer")]
    [Arguments("torus-plane-inward-inner")]
    [Arguments("torus-plane-inward-outer")]
    [Arguments("torus-torus")]
    public async Task Should_build_the_circular_spine_section_and_tangent_rails(string key)
    {
        var (first, second, hint, turn) = Case(key);
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first, second, hint, turn, out var result)).IsTrue();
        var patch = result!;
        var native = (await SolidCoreReference.ReadObservations("circular_rounds", "TEDTOOLKIT_CIRCULAR_ROUNDS_SOLIDCORE_REFERENCE"))[key];
        await Near(patch.Centerline.Circle.Radius, native[0]);
        await Near(patch.Section.Circle.Radius, native[1]);
        await Near(patch.Section.EndAngleRadians, native[2]);
        await Near(patch.Section.Circle.Center.OffsetFrom(Point(native, 3)).Length, 0);
        await Near(patch.FirstRail.Circle.Evaluate(0).OffsetFrom(Point(native, 6)).Length, 0);
        await Near(patch.SecondRail.Circle.Evaluate(0).OffsetFrom(Point(native, 9)).Length, 0);
        var angles = new Bounds2d(0, 0, Math.Abs(turn) * 180 / Math.PI, patch.Section.EndAngleRadians * 180 / Math.PI);
        var chart = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 4, 1).WithStepDomain(angles);
        for (var i = 12; i < native.Length; i += 5)
        {
            var uv = chart.ConvertStepToSpline(native[i] * angles.Max.X, native[i + 1] * angles.Max.Y);
            var point = patch.Surface.Evaluate(uv.X / chart.SplineDomain.Width, uv.Y / chart.SplineDomain.Height);
            await Near(point.OffsetFrom(Point(native, i + 2)).Length, 0);
            var center = patch.Centerline.Circle.Evaluate(native[i] * Math.Abs(turn));
            await Near(point.OffsetFrom(center).Length, native[1]);
        }

        foreach (var (support, rail, v) in new[] { (first, patch.FirstRail, 0d), (second, patch.SecondRail, 1d) })
        {
            var projector = new SurfaceProjector(support.Surface);
            foreach (var fraction in new[] { 0d, .24, .63, 1d })
            {
                var angle = Math.Abs(turn) * fraction;
                var u = chart.ConvertStepToSpline(angles.Max.X * fraction, 0).X / chart.SplineDomain.Width;
                var (point, du, dv) = patch.Surface.EvaluateWithDerivatives(u, v);
                await Near(rail.Circle.Evaluate(angle).OffsetFrom(point).Length, 0);
                await Assert.That(projector.TryProject(point, out var contact, 1e-8)).IsTrue();
                var (_, su, sv) = support.Surface.EvaluateWithDerivatives(contact.Parameters.X, contact.Parameters.Y);
                su.Cross(sv).TryNormalizeDirection(out var supportNormal);
                du.Cross(dv).TryNormalizeDirection(out var normal);
                await Near(Math.Abs(normal.Dot(supportNormal)), 1);
                await Near(patch.Centerline.Circle.Evaluate(angle).OffsetFrom(point).Dot(supportNormal), support.SignedOffset);
            }
        }
    }

    [Test]
    [Arguments("rim", true)]
    [Arguments("local-spindle", false)]
    public async Task Should_exchange_and_mesh_a_toroidal_sheet(string key, bool fullTurn)
    {
        var (first, second, hint, turn) = Case(key);
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first, second, hint, turn, out var result)).IsTrue();
        var patch = result!;
        var record = BrepConverter.ToRecord(patch.ToBrep());
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Edges.Length).IsEqualTo(fullTurn ? 3 : 4);
        if (fullTurn)
        {
            var seam = record.Loops.Single().Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
            await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        }
        var writer = new StepPart21Writer();
        var output = new StepGeometryWriter(writer).AddBrep(record);
        var exchange = StepPart21.Parse(writer.WriteFile("circular-round.stp", "AUTOMOTIVE_DESIGN"));
        var reader = new StepGeometryReader(exchange);
        var support = ((Reference)exchange.Entities[output.Faces.Single()].Parameters[2]).Id;
        await Assert.That(reader.ReadSurface(support).GetType()).IsEqualTo(fullTurn ? typeof(TorusSurface3d) : typeof(BSplineSurface));
        var restored = reader.ReadSurfaceModel(output.SurfaceModel!.Value).Single();
        var area = Math.Abs(turn) * patch.Section.Circle.Radius *
            (patch.Centerline.Circle.Radius * Math.PI / 2 + patch.Section.Circle.Radius);
        await Near(BrepOperations.Measure(record, 1e-8).SurfaceArea, area, 1e-7);
        await Near(BrepOperations.Measure(restored, 1e-8).SurfaceArea, area, 1e-7);
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(fullTurn ? 0 : 1);
        await Near(observed.Area, area, .012);
    }

    [Test]
    public async Task Should_follow_translated_and_tilted_supports()
    {
        var (first, second, hint, turn) = Case("cone-plane");
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first, second, hint, turn, out var original)).IsTrue();
        var frame = Frame3d.FromEulerAngles(.43, -.81, .23, new(17, -28, 41));
        var cone = (ConeSurface3d)first.Surface;
        var plane = (PlanarSurface3d)second.Surface;
        var transformedCone = new ConeSurface3d(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians);
        var transformedPlane = new PlanarSurface3d(frame.ToWorld(plane.Origin), frame.ToWorld(plane.AxisU), frame.ToWorld(plane.AxisV));
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first with { Surface = transformedCone },
            second with { Surface = transformedPlane }, frame.ToWorld(hint), turn, out var transformed)).IsTrue();
        foreach (var (u, v) in new[] { (0d, 0d), (.37, .61), (.8, .2), (1d, 1d) })
            await Near(transformed!.Surface.Evaluate(u, v).OffsetFrom(frame.ToWorld(original!.Surface.Evaluate(u, v))).Length, 0);
    }

    [Test]
    public async Task Should_refuse_irregular_stations_and_offsets()
    {
        var (first, second, _, _) = Case("rim");
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first, second, new(0, 0, 2), 1, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(first, second with { Surface = Cylinder(2) }, new(2, 0, 2), 1, out _)).IsFalse();
        var sphere = new RollingBallSupport(new SphereSurface3d(Frame3d.Identity, 4), -1);
        var offAxis = new SphereSurface3d(Frame3d.Identity.Translate(new(1, 0, 0)), 5);
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(sphere, sphere, new(1, 1, 1), 1, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(new(offAxis, -2.5), second, new(9, 0, 2), 1, out _)).IsFalse();
        var radius = double.Hypot(4, .25) - 1;
        var below = new RollingBallSupport(new SphereSurface3d(Frame3d.Identity, radius), 1);
        var above = new RollingBallSupport(new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, 8)), radius), 1);
        await Assert.That(ExactRoundBuilder.TryCreateCircularRound(below, above, new(.25, 0, 4), 1, out _)).IsFalse();
        await Assert.That(() => ExactRoundBuilder.TryCreateCircularRound(first, second, new(9, 0, 2), Math.Tau + .01, out _))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static (RollingBallSupport First, RollingBallSupport Second, Point3d Hint, double Sweep) Case(string key)
    {
        var bottom = Plane(0, -1);
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var torus = new TorusSurface3d(Frame3d.Identity, 7, 2);
        return key switch
        {
            "rim" => (new(bottom, -2.5), new(Cylinder(10), -2.5), new(8, 0, 2.5), Math.Tau),
            "local-spindle" => (new(bottom, -1), new(Cylinder(1.5), -1), new(.5, 0, 1), 2.1),
            "cone-plane" => (new(new ConeSurface3d(Frame3d.Identity, 3, Math.Atan(.5)), -1), new(Plane(6, 1), -1), new(3, 4, 5), 3.2),
            "sphere-plane-reversed" => (new(sphere, -1), new(bottom, -1), new(4, 0, 1), -1.7),
            "sphere-sphere" => (new(sphere, -1), new(new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, 4)), 5), -1), new(3, 0, 3), 2.2),
            "sphere-cylinder-upper" => (new(sphere, .5), new(Cylinder(3), .5), new(3, 0, 4), 2.5),
            "sphere-cylinder-lower" => (new(sphere, .5), new(Cylinder(3), .5), new(3, 0, -4), 2.5),
            "torus-plane-inner" => (new(torus, 1), new(Plane(0, 1), 1), new(4, 0, 1), 2.8),
            "torus-plane-outer" => (new(torus, 1), new(Plane(0, 1), 1), new(10, 0, 1), 2.8),
            "torus-plane-inward-inner" => (new(new TorusSurface3d(Frame3d.Identity, 30, 8), -.8), new(bottom, -.8), new(22, 0, .8), 1.6),
            "torus-plane-inward-outer" => (new(new TorusSurface3d(Frame3d.Identity, 30, 8), -.8), new(bottom, -.8), new(38, 0, .8), 1.6),
            "torus-torus" => (new(torus, 1), new(new TorusSurface3d(Frame3d.Identity.Translate(new(0, 0, 2)), 7, 2), 1),
                new(10, 0, 1), 4.1),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
    }

    private static PlanarSurface3d Plane(double height, double sign) => new(new(0, 0, height), new(1, 0, 0), new(0, sign, 0));

    private static CylinderSurface3d Cylinder(double radius) => new(Frame3d.Identity.Translate(new(0, 0, -12)), radius);

    private static Point3d Point(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);

    private static async Task Near(double actual, double expected, double tolerance = 1e-9) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance * Math.Max(1, Math.Abs(expected)));
}
