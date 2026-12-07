using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImplicitIsoCurveTests
{
    [Test]
    [Arguments("fixed-u")]
    [Arguments("fixed-v")]
    [Arguments("clamped-u")]
    [Arguments("clamped-v")]
    [Arguments("rational")]
    [Arguments("crease-left")]
    [Arguments("crease-right")]
    public async Task Should_match_native_uv_domains_knots_and_sided_jets(string name)
    {
        var native = (await CurvatureSampleReference.Read())["implicit-iso-" + name];
        var surface = name switch
        {
            "rational" => QuarterCylinder(),
            "crease-left" or "crease-right" => Crease(),
            _ => Patch(),
        };
        var fixedAxis = name is "fixed-u" or "clamped-u" ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var parameter = name == "clamped-u" ? 6 : name == "clamped-v" ? -8 : 1;
        var side = name == "crease-left" ? SplineKnotSide.Left : SplineKnotSide.Right;
        var iso = new SurfaceIsoCurve3d(surface, fixedAxis, parameter, SplineKnotSide.Left, clampFixedParameter: true);
        var site = native[3];
        await Assert.That(iso.FixedParameter).IsEqualTo(native[0]);
        await Assert.That(iso.DomainStart).IsEqualTo(native[1]);
        await Assert.That(iso.DomainEnd).IsEqualTo(native[2]);
        var uv = iso.EvaluateUv(site);
        await Assert.That(uv).IsEqualTo(new Point2d(native[5], native[6]));
        await Assert.That(iso.CreateUvLine().Evaluate(site).OffsetFrom(uv).Length).IsLessThan(2e-14);
        await Assert.That(iso.Evaluate(site, side).OffsetFrom(ReadPoint(native, 8)).Length).IsLessThan(2e-13);
        var jet = iso.EvaluateJet(site, side);
        await Assert.That(jet.Position.OffsetFrom(ReadPoint(native, 11)).Length).IsLessThan(2e-13);
        await Assert.That(jet.FirstDerivative.Subtract(ReadVector(native, 14)).Length).IsLessThan(2e-13);
        await Assert.That(jet.SecondDerivative.Subtract(ReadVector(native, 17)).Length).IsLessThan(2e-13);
        await Assert.That(jet.ThirdDerivative!.Value.Subtract(ReadVector(native, 20)).Length).IsLessThan(2e-13);
        var knots = iso.GetKnots();
        await Assert.That(knots.Length).IsEqualTo((int)native[4]);
        for (var i = 0; i < knots.Length; i++)
            await Assert.That(knots[i]).IsEqualTo((native[23 + 2 * i], (int)native[24 + 2 * i]));

        var extracted = iso.ToBSplineCurve();
        var extractedJet = extracted.EvaluateJet(site, side);
        await Assert.That(extractedJet.Position.OffsetFrom(jet.Position).Length).IsLessThan(2e-13);
        await Assert.That(extractedJet.FirstDerivative.Subtract(jet.FirstDerivative).Length).IsLessThan(2e-13);
    }

    [Test]
    public async Task Should_read_the_varying_axis_continuity_and_reject_invalid_inputs()
    {
        var crease = Crease();
        var u = new SurfaceIsoCurve3d(crease, SurfaceParameterAxis.V, 1);
        var v = new SurfaceIsoCurve3d(crease, SurfaceParameterAxis.U, .2);
        await Assert.That(u.GetKnotContinuities().MinimumInterior).IsEqualTo(SurfaceContinuityLevel.C0);
        await Assert.That(v.GetKnotContinuities().MinimumInterior).IsEqualTo(SurfaceContinuityLevel.Unlimited);
        await Assert.That(u.GetKnots(new(.39, .41)).Single()).IsEqualTo((.4d, 1));
        await Assert.That(() => new SurfaceIsoCurve3d(crease, SurfaceParameterAxis.U, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => u.Evaluate(1.1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => u.Evaluate(.4, (SplineKnotSide)20)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_extract_a_reversed_affine_uv_trace_in_its_authored_parameter()
    {
        var patch = QuarterCylinder();
        var uv = new BSplineCurve(1, [new(7, 1, 0), new(3, 1, 0)], [-2, -2, 8, 8], [2, 2]);
        var trace = new CurveOnSurface(patch, uv);
        var range = new ParameterInterval(-1, 7);
        var route = trace.TryExtractExactIsoparametricCurve(range, out var section);
        await Assert.That(route).IsTrue();
        var bounded = BrepCurveGeometry.ToBoundedSpline(trace, range, 1e-9);
        await Assert.That(bounded.Degree).IsEqualTo(2);
        await Assert.That(bounded.DomainStart).IsEqualTo(range.Min);
        await Assert.That(bounded.DomainEnd).IsEqualTo(range.Max);
        for (var i = 0; i <= 10; i++)
        {
            var t = range.Evaluate(i / 10d);
            var (point, derivative) = trace.EvaluateWithDerivative(t);
            var (actual, tangent) = section!.EvaluateWithDerivative(t);
            await Assert.That(actual.OffsetFrom(point).Length).IsLessThan(2e-13);
            await Assert.That(tangent.Subtract(derivative).Length).IsLessThan(2e-13);
            await Assert.That(bounded.Evaluate(t).OffsetFrom(point).Length).IsLessThan(2e-13);
        }
        var stored = CurveConverter.ToRecord(trace);
        await Assert.That(stored is SplineCurveRecord).IsTrue();
        var restored = CurveConverter.ToKernel(stored);
        await Assert.That(restored.Evaluate(2).OffsetFrom(trace.Evaluate(2)).Length).IsLessThan(2e-13);
    }

    [Test]
    public async Task Should_refuse_a_drifting_rational_or_clamped_uv_trace_for_exact_extraction()
    {
        var patch = QuarterCylinder();
        var range = new ParameterInterval(.2, .8);
        var drift = new BSplineCurve(1, [new(7, 1, 0), new(3, Math.BitIncrement(1), 0)], [0, 0, 1, 1]);
        var nonlinear = new BSplineCurve(1, [new(7, 1, 0), new(3, 1, 0)], [0, 0, 1, 1], [2, 1]);
        var outside = new BSplineCurve(1, [new(9, 1, 0), new(3, 1, 0)], [0, 0, 1, 1]);
        await Assert.That(new CurveOnSurface(patch, drift).TryExtractExactIsoparametricCurve(range, out _)).IsFalse();
        await Assert.That(new CurveOnSurface(patch, nonlinear).TryExtractExactIsoparametricCurve(range, out _)).IsFalse();
        await Assert.That(new CurveOnSurface(patch, outside).TryExtractExactIsoparametricCurve(new(0, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_read_a_sweep_iso_on_its_net_and_retain_the_definition_on_an_edge_copy()
    {
        var native = (await CurvatureSampleReference.Read())["screw-sweep-implicit-iso"];
        Point3d a = new(3, -2, 3), b = new(4, -2, 3), c = new(4, -2, 3.5), d = new(3, -2, 3.5);
        var body = BrepPrimitives.CreateScrewSweep([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a)], new(1, -2, 3), new(0, 0, 2), 2.8, .08, tolerance: .01);
        var bottom = body.Faces.ToArray().Single(face => face.ProceduralSweep is { } sweep &&
            Math.Abs(sweep.Evaluate(0, .5).Z - 3) < 1e-12);
        var support = new BrepFaceSurface3d(bottom);
        var outward = support.Evaluate(new(0, 0)).X < support.Evaluate(new(0, 1)).X;
        var iso = support.CreateIsoCurve(SurfaceParameterAxis.V, outward ? native[1] : 1 - native[1]);
        var site = native[0];
        var jet = iso.EvaluateJet(site);
        await Assert.That(jet.Position.OffsetFrom(ReadPoint(native, 2)).Length).IsLessThan(1e-12);
        await Assert.That(jet.FirstDerivative.Subtract(ReadVector(native, 5)).Length).IsLessThan(1e-12);
        await Assert.That(jet.SecondDerivative.Subtract(ReadVector(native, 8)).Length).IsLessThan(1e-11);
        await Assert.That(jet.ThirdDerivative!.Value.Subtract(ReadVector(native, 11)).Length).IsLessThan(1e-10);
        await Assert.That(iso.EvaluateWithDerivative(site, approximationTolerance: 0).Point.OffsetFrom(jet.Position).Length)
            .IsGreaterThan(1e-5);

        var rail = support.CreateIsoCurve(SurfaceParameterAxis.V, 0);
        var edges = body.Edges.ToArray();
        var railIndex = Array.FindIndex(edges, edge => edge.Interval.Min == rail.DomainStart && edge.Interval.Max == rail.DomainEnd &&
            new[] { 0d, .25, .5, .75, 1 }.All(s =>
                edge.Curve.Evaluate(edge.Interval.Evaluate(s)).OffsetFrom(rail.Evaluate(edge.Interval.Evaluate(s))).Length < body.Tolerance));
        await Assert.That(railIndex).IsGreaterThanOrEqualTo(0);
        edges[railIndex] = edges[railIndex] with { Curve = rail };
        var replaced = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());
        var id = new BrepEdgeId(railIndex);
        var copiedRail = (SurfaceIsoCurve3d)replaced.Copy().GetEdge(id).Curve;
        await Assert.That(copiedRail.Sweep).IsNotNull();
        await Assert.That(copiedRail.Evaluate(site)).IsEqualTo(rail.Evaluate(site));
        var shift = new Vector3d(1, -5, 6);
        var movedRail = (SurfaceIsoCurve3d)replaced.Translate(shift).GetEdge(id).Curve;
        await Assert.That(movedRail.Sweep).IsNotNull();
        await Assert.That(movedRail.Evaluate(site).OffsetFrom(rail.Evaluate(site).Along(shift, 1)).Length).IsLessThan(1e-12);
        var imported = BrepConverter.ToKernel(BrepConverter.ToRecord(replaced), validateTopology: true);
        await Assert.That(imported.IsManifoldSolid).IsTrue();
        await Assert.That(imported.GetEdge(id).Curve.Evaluate(site).OffsetFrom(rail.Evaluate(site)).Length).IsLessThan(1e-12);
    }

    private static BSplineSurface Patch() => new(1, 1, [default, new(0, 1, 0), new(1, 0, 1), new(1, 1, 2)],
        [0, 0, 2, 2], [-1, -1, 3, 3]);

    private static BSplineSurface QuarterCylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(2, 0, 0), new(2, 0, 4), new(2, 2, 0), new(2, 2, 4), new(0, 2, 0), new(0, 2, 4)],
            [2, 2, 2, 8, 8, 8], [-3, -3, 5, 5], [1, 1, w, w, 1, 1]);
    }

    private static BSplineSurface Crease() => new(1, 1, [default, new(0, 0, 1), new(1, 0, 0), new(1, 0, 1),
        new(1, 2, 0), new(1, 2, 1)], [0, 0, .4, 1, 1], [-1, -1, 3, 3]);

    private static Point3d ReadPoint(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);
    private static Vector3d ReadVector(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);
}
