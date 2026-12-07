using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class HighOrderRoundTests
{
    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_find_the_solidcore_equal_area_root_from_sharp_to_open_wedges(int order)
    {
        var native = (await ReadNative())[$"area-{order}"];
        double[] angles = [.05, .3, 1, Math.PI / 2, 2, 2.5, 3, 3.1];
        for (var i = 0; i < angles.Length; i++)
        {
            var weight = ExactRoundBuilder.GetEqualAreaThumbweight(order, angles[i]);
            await Assert.That(Math.Abs(weight - native[i])).IsLessThan(2e-11);
        }
        var nearFlat = ExactRoundBuilder.GetEqualAreaThumbweight(order, Math.PI - 1e-6);
        var lastRepresentable = ExactRoundBuilder.GetEqualAreaThumbweight(order, double.BitDecrement(Math.PI));
        await Assert.That(nearFlat).IsEqualTo(lastRepresentable).Within(1e-11);
    }

    [Test]
    [Arguments(2, "negative")]
    [Arguments(2, "positive")]
    [Arguments(3, "negative")]
    [Arguments(3, "positive")]
    [Arguments(4, "negative")]
    [Arguments(4, "positive")]
    public async Task Should_reproduce_the_rational_section_of_two_general_foot_jets(int order, string mode)
    {
        var row = (await ReadNative())[$"section-{order}-{mode}"];
        var weight = row[0];
        var a = new Point3d(1, -2, 3);
        var b = new Point3d(4, 1, -1);
        Vector3d[] first = [new(-2, .4, 1.1), new(.7, -1.2, .5), new(-.5, .9, 1.6), new(1.3, .8, -.8)];
        Vector3d[] second = [new(1.2, 1.3, -.6), new(.3, .2, -1.6), new(.6, -.5, .8), new(-.7, 1.1, .3)];
        var section = ExactRoundBuilder.CreateHighOrderSection(a, first.AsSpan(0, order), b, second.AsSpan(0, order), weight);
        await Assert.That(section.Degree).IsEqualTo(3 * order + 1);
        await Assert.That(section.ControlPoints.Length).IsEqualTo((int)row[1]);
        await Assert.That(section.Evaluate(0)).IsEqualTo(a);
        await Assert.That(section.Evaluate(1)).IsEqualTo(b);
        for (var i = 0; i < section.Weights.Length; i++)
        {
            var j = 2 + 4 * i;
            await Assert.That(section.Weights[i]).IsGreaterThan(0);
            await Assert.That(section.Weights[i] / section.Weights[0]).IsEqualTo(row[j]).Within(2e-12);
            await Assert.That(section.ControlPoints[i].OffsetFrom(ReadPoint(row, j + 1)).Length).IsLessThan(1e-12);
        }
        for (var i = 2 + 4 * section.Weights.Length; i < row.Length; i += 7)
        {
            var (point, tangent) = section.EvaluateWithDerivative(row[i]);
            await Assert.That(point.OffsetFrom(ReadPoint(row, i + 1)).Length).IsLessThan(1e-12);
            await Assert.That(tangent.Subtract(ReadVector(row, i + 4)).Length).IsLessThan(1e-11);
        }

        const double t = .63;
        var x = 1 - t;
        var fraction = Math.Pow(x, order + 1) / (Math.Pow(x, order + 1) + Math.Pow(t, order + 1));
        var footA = EvaluateTaylor(a, first, order, -t / (1 - weight + weight * t));
        var footB = EvaluateTaylor(b, second, order, (t - 1) / (1 - weight * t));
        var independent = footB.Along(footA.OffsetFrom(footB), fraction);
        await Assert.That(section.Evaluate(t).OffsetFrom(independent).Length).IsLessThan(1e-12);
        await Assert.That(section.EvaluateWithDerivative(0).Derivative.Add(first[0].Divide(1 - weight)).Length).IsLessThan(1e-12);
        await Assert.That(section.EvaluateWithDerivative(1).Derivative.Subtract(second[0].Divide(1 - weight)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(2, "square", true)]
    [Arguments(2, "square", false)]
    [Arguments(2, "acute", true)]
    [Arguments(2, "acute", false)]
    [Arguments(3, "square", true)]
    [Arguments(3, "square", false)]
    [Arguments(3, "acute", true)]
    [Arguments(3, "acute", false)]
    [Arguments(4, "square", true)]
    [Arguments(4, "square", false)]
    [Arguments(4, "acute", true)]
    [Arguments(4, "acute", false)]
    public async Task Should_match_the_planar_procedural_definition_and_support_contact(int order, string angle, bool equalArea)
    {
        var row = (await ReadNative())[$"planar-{order}-{angle}-{(equalArea ? "equal-area" : "fixed")}"];
        var wedge = row[0];
        const double radius = 1.5;
        const double length = 4;
        var direction = angle == "square" ? new Vector3d(0, 0, 1) : new(.5, 0, Math.Sqrt(3) / 2);
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), direction);
        var distanceFromEdge = radius / Math.Tan(wedge / 2);
        var centerStart = new Point3d(distanceFromEdge, 0, radius);
        var centerEnd = new Point3d(distanceFromEdge, length, radius);
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderPlanarRound(new(first, radius), new(second, radius),
            centerStart, centerEnd, order, out var result, thumbweight: equalArea ? null : .3)).IsTrue();
        var patch = result!;
        await Assert.That(patch.Order).IsEqualTo(order);
        await Assert.That(patch.Thumbweight).IsEqualTo(row[1]).Within(2e-12);
        for (var i = 4; i < row.Length; i += 11)
        {
            var (point, along, across) = patch.Surface.EvaluateWithDerivatives(length * row[i], row[i + 1]);
            await Assert.That(point.OffsetFrom(ReadPoint(row, i + 2)).Length).IsLessThan(1e-10);
            await Assert.That(along.Scale(length).Subtract(ReadVector(row, i + 5)).Length).IsLessThan(1e-10);
            await Assert.That(across.Subtract(ReadVector(row, i + 8)).Length).IsLessThan(1e-10);
        }

        await AssertContact(patch.Section, 0, new(0, 0, 1), order, (int)row[2]);
        await AssertContact(patch.Section, 1, new(direction.Z, 0, -direction.X), order, (int)row[3]);
        if (equalArea)
        {
            var expected = radius * radius * (1 / Math.Tan(wedge / 2) - (Math.PI - wedge) / 2);
            await Assert.That(MeasureRemovedArea(patch.Section)).IsEqualTo(expected).Within(2e-9);
        }
    }

    [Test]
    public async Task Should_round_trip_the_exact_planar_patch_with_reversed_spine_and_support_orientation()
    {
        var origin = new Point3d(1e6, -3, 2e6);
        var first = new PlanarSurface3d(origin, new(0, 1, 0), new(2, 1, 0));
        var second = new PlanarSurface3d(origin, new(0, 2, 0), new(0, 1, 4));
        var start = new Point3d(origin.X + 2, 8, origin.Z + 2);
        var end = new Point3d(origin.X + 2, 2, origin.Z + 2);
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderPlanarRound(new(first, -2), new(second, 2),
            start, end, 4, out var result)).IsTrue();
        var patch = result!;
        var body = patch.ToBrep();
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);
        await Assert.That(restored.Faces.Length).IsEqualTo(1);
        await Assert.That(restored.Edges.Length).IsEqualTo(4);
        await Assert.That(restored.GetFace(new(0)).Surface.Evaluate(1.5, .7)).IsEqualTo(patch.Surface.Evaluate(1.5, .7));
        await Assert.That(patch.FirstRail.Start.Y).IsEqualTo(8);
        await Assert.That(patch.SecondRail.End.Y).IsEqualTo(2);
        await Assert.That(Math.Abs(patch.FirstRail.Start.Z - origin.Z)).IsLessThan(1e-10);
        await Assert.That(Math.Abs(patch.SecondRail.End.X - origin.X)).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_reject_invalid_weights_wedges_and_nonsolving_planes()
    {
        await Assert.That(() => ExactRoundBuilder.GetEqualAreaThumbweight(1, .2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ExactRoundBuilder.GetEqualAreaThumbweight(5, .2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ExactRoundBuilder.GetEqualAreaThumbweight(2, Math.PI)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ExactRoundBuilder.CreateHighOrderSection(default, [new(1, 0, 0), default],
            new(1, 0, 0), [new(1, 0, 0), default], 1)).Throws<ArgumentOutOfRangeException>();
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderPlanarRound(new(plane, 2), new(plane, 2),
            default, new(1, 0, 0), 2, out _)).IsFalse();
    }

    private static Point3d EvaluateTaylor(Point3d origin, Vector3d[] derivatives, int degree, double t)
    {
        var position = origin;
        var coefficient = 1d;
        for (var i = 0; i < degree; i++)
        {
            coefficient *= t / (i + 1);
            position = position.Along(derivatives[i], coefficient);
        }
        return position;
    }

    private static async Task AssertContact(BSplineCurve curve, double at, Vector3d normal, int order, int nativeOrder)
    {
        await Assert.That(nativeOrder).IsEqualTo(order + 2);
        var derivatives = new Vector3d[nativeOrder];
        curve.EvaluateDerivatives(at, derivatives);
        for (var i = 0; i < derivatives.Length - 1; i++)
            await Assert.That(Math.Abs(derivatives[i].Dot(normal))).IsLessThan(1e-8);
        await Assert.That(Math.Abs(derivatives[^1].Dot(normal))).IsGreaterThan(1e-3);
    }

    private static double MeasureRemovedArea(BSplineCurve section)
    {
        var area = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(40))
        {
            var sample = node.MapTo(0, 1);
            var (point, derivative) = section.EvaluateWithDerivative(sample.Location);
            area += sample.Weight * (point.X * derivative.Z - point.Z * derivative.X);
        }
        return .5 * area;
    }

    private static Point3d ReadPoint(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Vector3d ReadVector(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
}
