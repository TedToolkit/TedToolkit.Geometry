namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class HighOrderRoundStationTests
{
    private const double Radius = .4;
    private const double Parameter = .43;
    private const double Height = 4 * Parameter;

    [Test]
    [Arguments("curved", 2)]
    [Arguments("curved", 3)]
    [Arguments("curved", 4)]
    [Arguments("extended", 4)]
    [Arguments("knot-left", 3)]
    [Arguments("knot-right", 3)]
    [Arguments("square", 4)]
    [Arguments("rational-cylinder", 4)]
    public async Task Should_match_the_solved_native_station_and_section(string kind, int order)
    {
        var sample = CreateCase(kind);
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(sample.First, sample.Second, sample.Leader,
            Parameter, order, out var solved)).IsTrue();
        var station = solved!;
        var row = (await SolidCoreReference.ReadObservations("high_order_rounds",
            "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE"))[$"station-{kind}-{order}"];
        await Assert.That(station.Thumbweight).IsEqualTo(row[0]).Within(1e-11);
        await Assert.That(station.Center.OffsetFrom(ReadPoint(row, 1)).Length).IsLessThan(1e-11);
        await Assert.That(station.Center.OffsetFrom(sample.Center).Length).IsLessThan(1e-12);
        var width = 8 + order * 3;
        await CompareContact(station.First, row, 4, order);
        await CompareContact(station.Second, row, 4 + width, order);
        for (var i = 4 + 2 * width; i < row.Length; i += 7)
        {
            var (point, derivative) = station.Section.EvaluateWithDerivative(row[i]);
            await Assert.That(point.OffsetFrom(ReadPoint(row, i + 1)).Length).IsLessThan(1e-11);
            await Assert.That(derivative.Subtract(ReadVector(row, i + 4)).Length).IsLessThan(1e-10);
        }

        var direction = new Vector3d(0, 1, 0);
        await Assert.That(station.Center.OffsetFrom(sample.Leader.Evaluate(Parameter)).Dot(direction)).IsEqualTo(0).Within(1e-12);
        await Assert.That(station.Center.OffsetFrom(station.First.Point).Subtract(station.First.Normal.Scale(Radius)).Length)
            .IsLessThan(1e-12);
        await Assert.That(station.Center.OffsetFrom(station.Second.Point).Subtract(station.Second.Normal.Scale(Radius)).Length)
            .IsLessThan(1e-12);
        await Assert.That(station.First.RadiusDerivatives[^1].Cross(station.First.Normal).Length).IsLessThan(1e-11);
        await Assert.That(station.Second.RadiusDerivatives[^1].Length).IsLessThan(1e-11);

        if (kind == "rational-cylinder")
        {
            var radial = station.First.Point.OffsetFrom(new(0, Height, 0));
            await Assert.That(radial.Length).IsEqualTo(2).Within(1e-12);
            var expected = 2 * Radius * (2 + sample.Center.X - Radius) / ((2 - Radius) * (2 - Radius));
            await Assert.That(station.First.RadiusDerivatives[0].X).IsEqualTo(expected).Within(1e-12);
        }
        else
        {
            var slope = kind == "square" ? 0 : .5;
            var curvature = kind == "square" ? 0 : kind == "knot-right" ? 1.2 : .5;
            var scale = Math.Sqrt(1 + slope * slope);
            var speed = Radius * (1 + slope / scale) / (1 - Radius * curvature / (scale * scale * scale));
            await Assert.That(station.First.RadiusDerivatives[0].X).IsEqualTo(speed).Within(1e-12);
            await Assert.That(station.First.RadiusDerivatives[0].Z).IsEqualTo(slope * speed).Within(1e-12);
        }
        if (kind == "extended")
            await Assert.That(station.First.Parameters.Y).IsGreaterThan(1);
    }

    [Test]
    public async Task Should_reject_a_singular_station_and_accept_a_fixed_section_weight()
    {
        var sample = CreateCase("curved");
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(sample.First, sample.First, sample.Leader,
            Parameter, 3, out _)).IsFalse();
        var stationary = new LineSegment3d(default, default);
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(sample.First, sample.Second, stationary,
            .5, 3, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryCreateHighOrderSectionAt(sample.First, sample.Second, sample.Leader,
            Parameter, 3, out var fixedWeight, thumbweight: .35)).IsTrue();
        await Assert.That(fixedWeight!.Thumbweight).IsEqualTo(.35);
        await Assert.That(fixedWeight.Center.OffsetFrom(sample.Center).Length).IsLessThan(1e-12);
    }

    private static (RoundStationSupport First, RoundStationSupport Second, LineSegment3d Leader, Point3d Center) CreateCase(string kind)
    {
        var square = kind == "square";
        var cylinder = kind == "rational-cylinder";
        SplineKnotSide? side = kind switch
        {
            "knot-left" => SplineKnotSide.Left,
            "knot-right" => SplineKnotSide.Right,
            _ => null,
        };
        var height = square ? 0 : .25;
        var slope = 2 * height;
        var norm = Math.Sqrt(1 + slope * slope);
        var radiusAtCenter = (2 - Radius) * Math.Sqrt(.5);
        var center = cylinder ? new Point3d(radiusAtCenter, Height, radiusAtCenter) :
            new(1 - Radius * slope / norm, Height, height + Radius / norm);
        var maxV = kind == "extended" ? 1d : 4;
        ISurface3d first = cylinder ? RationalCylinder(maxV) : ParabolicSupport(height, maxV, side.HasValue);
        var wall = new PlanarSurface3d(new(center.X - Radius, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var guide = new Point3d(center.X + .11, 0, center.Z - .07);
        var leader = new LineSegment3d(guide, guide.Along(new(0, 1, 0), 4));
        var startU = cylinder ? .41 : side.HasValue ? 1 : .91;
        return (new(new(first, Radius), new(startU, Height - .13), side),
            new(new(wall, Radius), new(Height + .19, center.Z + .08)), leader, center);
    }

    private static BSplineSurface ParabolicSupport(double height, double maxV, bool hasJoint)
    {
        (double X, double Z)[] profile = hasJoint
            ? [(0, 0), (.5, 0), (1, .25), (1.5, .5), (2, 1.35)]
            : [(0, 0), (1, 0), (2, 4 * height)];
        var controls = profile.SelectMany(point => new Point3d[]
            { new(point.X, 0, point.Z), new(point.X, maxV, point.Z) }).ToArray();
        double[] knots = hasJoint ? [0, 0, 0, 1, 1, 2, 2, 2] : [0, 0, 0, 2, 2, 2];
        return new(2, 1, controls, knots, [0, 0, maxV, maxV]);
    }

    private static HomogeneousBSplineSurface RationalCylinder(double maxV)
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(new(2, 0, 0), 1), new(new(2, maxV, 0), 1),
                new(new(2 * w, 0, 2 * w), w), new(new(2 * w, maxV * w, 2 * w), w),
                new(new(0, 0, 2), 1), new(new(0, maxV, 2), 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, maxV, maxV]);
    }

    private static async Task CompareContact(RoundStationContact contact, double[] row, int start, int order)
    {
        await Assert.That(contact.Parameters.X).IsEqualTo(row[start]).Within(1e-12);
        await Assert.That(contact.Parameters.Y).IsEqualTo(row[start + 1]).Within(1e-12);
        await Assert.That(contact.Point.OffsetFrom(ReadPoint(row, start + 2)).Length).IsLessThan(1e-12);
        await Assert.That(contact.Normal.Subtract(ReadVector(row, start + 5)).Length).IsLessThan(1e-12);
        await Assert.That(contact.RadiusDerivatives.Length).IsEqualTo(order);
        for (var i = 0; i < order; i++)
            await Assert.That(contact.RadiusDerivatives[i].Subtract(ReadVector(row, start + 8 + 3 * i)).Length).IsLessThan(1e-10);
    }

    private static Point3d ReadPoint(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Vector3d ReadVector(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);
}
