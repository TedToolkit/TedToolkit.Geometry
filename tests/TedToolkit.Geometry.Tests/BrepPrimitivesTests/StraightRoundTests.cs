using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class StraightRoundTests
{
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("planes")]
    [Arguments("skew-planes")]
    [Arguments("plane-cylinder-positive")]
    [Arguments("plane-cylinder-negative")]
    [Arguments("cylinders-positive")]
    [Arguments("cylinders-negative")]
    public async Task Should_build_the_native_straight_spine_and_ordered_tangent_rails(string key)
    {
        var (first, second, start, end) = Case(key);
        var built = ExactRoundBuilder.TryCreateStraightRound(first, second, start, end, out var round);
        await Assert.That(built).IsTrue();
        var patch = round!;
        var native = (await SolidCoreReference.ReadObservations("straight_rounds", "TEDTOOLKIT_STRAIGHT_ROUNDS_SOLIDCORE_REFERENCE"))[key];
        var length = patch.Surface.DomainU.End;
        await Near(length, native[0]);
        await Near(patch.Section.EndAngleRadians, native[1]);
        await Near(patch.Cylinder.Radius, native[2]);
        Point3d[] points = [patch.Centerline.Start, patch.Centerline.End, patch.FirstRail.Start, patch.FirstRail.End,
            patch.SecondRail.Start, patch.SecondRail.End];
        for (var i = 0; i < points.Length; i++)
            await Near(points[i].OffsetFrom(ReadPoint(native, 3 + 3 * i)).Length, 0);
        for (var i = 21; i < native.Length; i += 5)
        {
            var point = patch.Surface.Evaluate(native[i] * length, native[i + 1]);
            await Near(point.OffsetFrom(ReadPoint(native, i + 2)).Length, 0);
            await Near(point.OffsetFrom(patch.Centerline.Evaluate(native[i])).Length, patch.Cylinder.Radius);
        }

        foreach (var (support, v) in new[] { (first, 0d), (second, 1d) })
        {
            var projector = new SurfaceProjector(support.Surface);
            foreach (var fraction in new[] { 0d, .27, .69, 1d })
            {
                var (point, du, dv) = patch.Surface.EvaluateWithDerivatives(length * fraction, v);
                await Assert.That(projector.TryProject(point, out var contact, 1e-9)).IsTrue();
                var (u, w) = (contact.Parameters.X, contact.Parameters.Y);
                var (_, su, sv) = support.Surface.EvaluateWithDerivatives(u, w);
                su.Cross(sv).TryNormalizeDirection(out var supportNormal);
                du.Cross(dv).TryNormalizeDirection(out var patchNormal);
                await Near(Math.Abs(supportNormal.Dot(patchNormal)), 1);
                await Near(patch.Centerline.Evaluate(fraction).OffsetFrom(point).Dot(supportNormal), support.SignedOffset);
            }
        }
        var section = patch.Section.ToBSplineCurve();
        var jet = section.EvaluateJet(.41, SplineKnotSide.Right);
        await Assert.That(jet.TryGetFrenetFrame(out var frame)).IsTrue();
        await Near(frame.Curvature, 1 / patch.Cylinder.Radius);

        await Assert.That(ExactRoundBuilder.TryCreateStraightRound(second, first, start, end, out var swapped)).IsTrue();
        await Near(swapped!.FirstRail.Start.OffsetFrom(patch.SecondRail.Start).Length, 0);
        await Near(swapped.SecondRail.End.OffsetFrom(patch.FirstRail.End).Length, 0);
        await Near(swapped.Surface.Evaluate(.44 * length, .3).OffsetFrom(patch.Surface.Evaluate(.44 * length, .7)).Length, 0);
    }

    [Test]
    public async Task Should_exchange_the_rounded_patch_as_an_analytic_sheet()
    {
        var (first, second, start, end) = Case("planes");
        await Assert.That(ExactRoundBuilder.TryCreateStraightRound(first, second, start, end, out var patch)).IsTrue();
        var original = BrepConverter.ToRecord(patch!.ToBrep());
        original.ValidateTopology(requireMatchingTrimParameters: true);
        var file = new StepPart21Writer();
        var items = new StepGeometryWriter(file).AddBrep(original);
        var exchange = StepPart21.Parse(file.WriteFile("straight-round.stp", "AUTOMOTIVE_DESIGN"));
        var reader = new StepGeometryReader(exchange);
        var support = ((Reference)exchange.Entities[items.Faces.Single()].Parameters[2]).Id;
        await Assert.That(reader.ReadSurface(support)).IsTypeOf<CylinderSurface3d>();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "EDGE_CURVE")).IsEqualTo(4);
        var shell = exchange.Entities.Values.Single(entity => entity.Name == "OPEN_SHELL");
        await Assert.That(((List)shell.Parameters[1]).Items.Length).IsEqualTo(1);
        var restored = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        restored.ValidateTopology();
        await Near(BrepOperations.Measure(original, 1e-8).SurfaceArea, 80 * Math.PI, 1e-8);
        await Near(BrepOperations.Measure(restored, 1e-8).SurfaceArea, 80 * Math.PI, 1e-8);
        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.015) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(1);
        await Assert.That(observed.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(vertices => vertices.Length - 1));
        await Near(observed.Area, 80 * Math.PI, .002);
    }

    [Test]
    public async Task Should_decline_pairs_without_a_regular_straight_round()
    {
        var plane = new RollingBallSupport(Plane(default, Y), 1);
        var cylinder = new RollingBallSupport(Cylinder(default), -1);
        var start = new Point3d(2, 1, 0);
        var end = new Point3d(2, 1, 6);
        var invalid = new (RollingBallSupport First, RollingBallSupport Second)[]
        {
            (plane, new(Plane(new(0, 2, 0), Y), -1)),
            (new(Plane(new(0, 2, 0), Y), 1), cylinder),
            (new(Plane(new(0, 3, 0), Y), 1), cylinder),
            (new(Plane(default, Z), 1), cylinder),
            (cylinder, new(Cylinder(new(7, 0, 0)), -1)),
            (new(Cylinder(default, radius: 1), -1), plane),
        };
        foreach (var (first, second) in invalid)
        {
            var built = ExactRoundBuilder.TryCreateStraightRound(first, second, start, end, out var round);
            await Assert.That(built).IsFalse();
            await Assert.That(round).IsNull();
        }
        await Assert.That(ExactRoundBuilder.TryCreateStraightRound(plane, cylinder, start, start, out _)).IsFalse();
        await Assert.That(() => ExactRoundBuilder.TryCreateStraightRound(plane, cylinder with { SignedOffset = -2 }, start, end, out _))
            .Throws<ArgumentException>();
    }

    private static (RollingBallSupport First, RollingBallSupport Second, Point3d Start, Point3d End) Case(string name)
    {
        var o = new Point3d(10, 30, -7);
        return name switch
        {
            "planes" => (new(Plane(new(0, 30, 0), Y), -4), new(Plane(new(0, 0, 20), Z), -4),
                new(0, 26, 16), new(40, 26, 16)),
            "skew-planes" => (new(Plane(o, Y), 2), new(Plane(o, new(0, .6, .8)), -2),
                new(20, 32, -11), new(0, 32, -11)),
            "plane-cylinder-positive" => PlaneCylinder(3),
            "plane-cylinder-negative" => PlaneCylinder(-3),
            "cylinders-positive" => CylinderPair(2),
            "cylinders-negative" => CylinderPair(-2),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static (RollingBallSupport, RollingBallSupport, Point3d, Point3d) PlaneCylinder(double x) =>
        (new(Plane(default, Y), 1), new(Cylinder(default), -1), new(x, 1, 1), new(x, 1, 8));

    private static (RollingBallSupport, RollingBallSupport, Point3d, Point3d) CylinderPair(double y) =>
        (new(Cylinder(default), -1), new(Cylinder(new(4, 0, 10), reversed: true), -1), new(2, y, 0), new(2, y, 6));

    private static PlanarSurface3d Plane(Point3d origin, Vector3d normal)
    {
        var basis = Frame3d.FromPlane(normal, 0);
        return new(origin, basis.XAxis, basis.YAxis);
    }

    private static CylinderSurface3d Cylinder(Point3d origin, bool reversed = false, double radius = 4)
    {
        Frame3d.TryCreate(origin, new(1, 0, 0), new(0, reversed ? -1 : 1, 0), out var frame);
        return new(frame, radius);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Near(double actual, double expected, double tolerance = 2e-10) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance * Math.Max(1, Math.Abs(expected)));
}
