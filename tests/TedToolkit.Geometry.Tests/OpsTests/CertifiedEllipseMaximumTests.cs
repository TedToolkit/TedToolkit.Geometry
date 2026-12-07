using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class CertifiedEllipseMaximumTests
{
    private const double Radians = Math.PI / 180;
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly PlaneProjection3d Xy = PlaneProjection3d.Parallel(default, Z);

    [Test]
    [Arguments("original", 2)]
    [Arguments("excluded", 0)]
    [Arguments("edge-on", -1)]
    [Arguments("corners", 2)]
    [Arguments("interior-rotated", 2)]
    [Arguments("stationary-end", -1)]
    [Arguments("projected-circle", -1)]
    public async Task Should_match_pinned_ellipse_arc_maximum_sets_in_model_space(string name, int count)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))[$"certified-ellipse-all-{name}"];
        await Assert.That(expected[0]).IsEqualTo(count);
        var query = Create(name);
        if (count < 0)
        {
            await Assert.That(() => Find(query)).Throws<NotSupportedException>();
            return;
        }

        var result = Find(query);
        await Assert.That(result.Length).IsEqualTo(count);
        var arc = new EllipticalArc3d((Ellipse3d)CurveConverter.ToKernel(query.Ellipse), query.Start, query.Sweep);
        var unmatched = result.ToList();
        for (var i = 0; i < count; i++)
        {
            var row = 1 + i * 9;
            // Rust uses a rational spline parameter. Compare the original spatial witnesses.
            var first = new Point3d(expected[row + 3], expected[row + 4], expected[row + 5]);
            var second = new Point3d(expected[row + 6], expected[row + 7], expected[row + 8]);
            var closest = unmatched.OrderBy(hit => hit.Start.FirstPoint.OffsetFrom(first).Length +
                hit.Start.SecondPoint.OffsetFrom(second).Length).First();
            unmatched.Remove(closest);
            await Assert.That(closest.Start.FirstPoint.OffsetFrom(first).Length).IsLessThan(2e-7);
            await Assert.That(closest.Start.SecondPoint.OffsetFrom(second).Length).IsLessThan(2e-7);
            await Assert.That(closest.Distance).IsEqualTo(expected[row + 2]).Within(2e-11);
            await Assert.That(closest.IsRange).IsFalse();
            await VerifyWitness(arc, closest, query.Normal);
        }
        if (name == "original")
        {
            foreach (var maximum in result)
            {
                var s = maximum.Start.FirstParameter;
                var t = maximum.Start.SecondParameter;
                await Assert.That((s is > 0 and < 1) != (t is > 0 and < 1)).IsTrue();
                await Assert.That(maximum.Distance).IsEqualTo(6.327472493603755).Within(2e-11);
            }
        }
        if (name == "interior-rotated")
            await VerifyInteriorPairs(arc, result, query.Normal);
    }

    [Test]
    [Arguments("interior", 10d)]
    [Arguments("interior-oblique", 8d)]
    public async Task Should_certify_both_interior_major_axis_pairs_in_analytic_parameters(string name, double diameter)
    {
        var query = Create(name);
        var result = Find(query);
        await Assert.That(result.Length).IsEqualTo(2);
        var native = await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
        await Assert.That(native[$"certified-ellipse-all-{name}"].Single()).IsEqualTo(-1);
        var arc = new EllipticalArc3d(new Ellipse3d(Frame3d.Identity, 5, 2), query.Start, query.Sweep);
        await VerifyInteriorPairs(arc, result, query.Normal);
        await Assert.That(result[0].Distance).IsEqualTo(diameter).Within(2e-11);
        await Assert.That(result[1].Distance).IsEqualTo(diameter).Within(2e-11);
        await Assert.That(result.Min(hit => hit.Start.FirstPoint.X)).IsEqualTo(-5).Within(2e-11);
        await Assert.That(result.Max(hit => hit.Start.FirstPoint.X)).IsEqualTo(5).Within(2e-11);
    }

    [Test]
    public async Task Should_use_each_clipped_interval_and_support_reversed_arc_traversal()
    {
        var support = new Ellipse3d(Frame3d.Identity, 4, 2);
        const double start = 13 * Radians;
        const double sweep = 46 * Radians;
        var forward = new EllipticalArc3d(support, start, sweep);
        var reverse = new EllipticalArc3d(support, start + sweep, -sweep);
        var direct = CertifiedProjectedCurveMaxima.FindAll(forward, forward, Xy, firstInterval: new(.1, .3), secondInterval: new(.6, .9)).Single();
        var reversed = CertifiedProjectedCurveMaxima.FindAll(reverse, reverse, Xy, firstInterval: new(.7, .9), secondInterval: new(.1, .4)).Single();
        await Assert.That(direct.Start.FirstParameter).IsEqualTo(.1);
        await Assert.That(direct.Start.SecondParameter).IsEqualTo(.9);
        await Assert.That(reversed.Start.FirstParameter).IsEqualTo(.9);
        await Assert.That(reversed.Start.SecondParameter).IsEqualTo(.1);
        await Assert.That(direct.Start.FirstPoint.OffsetFrom(reversed.Start.FirstPoint).Length).IsLessThan(2e-13);
        await Assert.That(direct.Start.SecondPoint.OffsetFrom(reversed.Start.SecondPoint).Length).IsLessThan(2e-13);
        await Assert.That(direct.Distance).IsEqualTo(reversed.Distance).Within(2e-13);
    }

    [Test]
    public async Task Should_refuse_closed_seams_distinct_definitions_and_circles_in_the_certified_path()
    {
        var ellipse = new Ellipse3d(Frame3d.Identity, 4, 2);
        var arc = new EllipticalArc3d(ellipse, 0, 1);
        var shifted = new EllipticalArc3d(ellipse, .25, 1);
        var closed = new EllipticalArc3d(ellipse, 0, Math.Tau);
        var circle = new EllipticalArc3d(new Ellipse3d(Frame3d.Identity, 2, 2), 0, 1);
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(arc, shifted, Xy)).Throws<NotSupportedException>();
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(closed, closed, Xy)).Throws<NotSupportedException>();
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(circle, circle, Xy)).Throws<NotSupportedException>();
        await Assert.That(() => CertifiedProjectedCurveMaxima.FindAll(arc, arc, Xy, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static CurvePairMaximum[] Find(EllipseCase query) =>
        ProjectedCurveMaximumOperations.FindAllOnEllipseArc(query.Ellipse, query.Start, query.Sweep,
            PlaneProjection3d.Parallel(new(4, -3, 7), query.Normal), distanceTolerance: 1e-5, minimumDistance: query.Target);

    private static EllipseCase Create(string name)
    {
        if (name is "original" or "excluded" or "edge-on")
            return new(new(new(1.9892188469923955, -3.246996295465655, -3.4858186076942532), new(1, 0, 0), new(0, 1, 0),
                4.723327346620286, 2.505285780586296), -90 * Radians, 191.59684508222117 * Radians,
                name == "edge-on" ? new(1, 0, 0) : Z, name == "excluded" ? 7.327472493603755 : null);
        return name switch
        {
            "corners" => Simple(13, 59, 4, Z),
            "interior" => Simple(-27, 208, 5, Z),
            "interior-oblique" => Simple(-27, 208, 5, new(.6, 0, .8)),
            "interior-rotated" => Simple(-27, 208, 5, new(.36, .48, .8)),
            "stationary-end" => Simple(0, 180, 4, Z),
            "projected-circle" => Simple(13, 59, 2.5, new(.6, 0, .8)),
            _ => throw new ArgumentException("Unknown ellipse maximum test case.", nameof(name)),
        };

        static EllipseCase Simple(double start, double end, double radius, Vector3d normal) =>
            new(new(default, new(1, 0, 0), new(0, 1, 0), radius, 2), start * Radians, (end - start) * Radians, normal);
    }

    private static async Task VerifyInteriorPairs(EllipticalArc3d arc, CurvePairMaximum[] result, Vector3d normal)
    {
        var a = normal.Cross(new(arc.Ellipse.XRadius, 0, 0)).Cross(normal);
        var b = normal.Cross(new(0, arc.Ellipse.YRadius, 0)).Cross(normal);
        var majorSquared = .5 * (a.LengthSquared + b.LengthSquared + double.Hypot(a.LengthSquared - b.LengthSquared, 2 * a.Dot(b)));
        foreach (var maximum in result)
        {
            await Assert.That(maximum.Start.FirstParameter is > 0 and < 1 && maximum.Start.SecondParameter is > 0 and < 1).IsTrue();
            await Assert.That(maximum.Distance).IsEqualTo(2 * Math.Sqrt(majorSquared)).Within(2e-11);
            await VerifyWitness(arc, maximum, normal);
        }
        await Assert.That(result[0].Start.FirstPoint.OffsetFrom(result[1].Start.SecondPoint).Length).IsLessThan(1e-9);
        await Assert.That(result[1].Start.FirstPoint.OffsetFrom(result[0].Start.SecondPoint).Length).IsLessThan(1e-9);
    }

    private static async Task VerifyWitness(EllipticalArc3d arc, CurvePairMaximum maximum, Vector3d normal)
    {
        var witness = maximum.Start;
        var first = arc.EvaluateJet(witness.FirstParameter);
        var second = arc.EvaluateJet(witness.SecondParameter);
        await Assert.That(first.Position.OffsetFrom(witness.FirstPoint).Length).IsLessThan(1e-13);
        await Assert.That(second.Position.OffsetFrom(witness.SecondPoint).Length).IsLessThan(1e-13);
        var gap = first.Position.OffsetFrom(second.Position);
        var projected = normal.Cross(gap).Cross(normal);
        await Assert.That(projected.Length).IsEqualTo(maximum.Distance).Within(1e-13);
        if (witness.FirstParameter is > 0 and < 1)
            await Assert.That(Math.Abs(projected.Dot(first.FirstDerivative))).IsLessThan(1e-8);
        if (witness.SecondParameter is > 0 and < 1)
            await Assert.That(Math.Abs(projected.Dot(second.FirstDerivative))).IsLessThan(1e-8);
    }

    private readonly record struct EllipseCase(EllipseRecord Ellipse, double Start, double Sweep, Vector3d Normal, double? Target = null);
}
