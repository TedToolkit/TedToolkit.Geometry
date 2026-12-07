using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class PlacedRevolutionFormTests
{
    private static readonly Point3d Origin = new(.5, .25, -.5);
    private static readonly Vector3d Axis = new(.6, 0, .8);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly LineSegment3d Line = new(new(2, 0, 0), new(2, 0, 1));
    private static readonly Transform3d Placement = Transform3d.FromRowVectorMatrix(
        [-1.4, .3, .1, .25, .25, 1.1, -.35, -.125, .4, 0, .9, .0625, 2, -3, .75, .8]);
    private static readonly Frame3d Meridian = Frame3d.TryCreate(new(3, 0, 0), new(1, 0, 0), Z, out var frame)
        ? frame : throw new InvalidOperationException("Invalid meridian frame.");

    [Test]
    public async Task Should_match_the_generated_net_in_both_orders_and_place_it_after_rotation()
    {
        var rust = await ReadRust();
        foreach (var item in Cases())
        {
            var form = SurfaceSplineForm.Create(new RevolutionFaceLabel(item.Revolution), item.Domain);
            var (homogeneous, modeled) = item.Revolution.ToHomogeneousSplineForm(item.Domain);
            await Assert.That(form.ModeledDomain).IsEqualTo(modeled);
            await AssertNet(homogeneous, modeled, rust[item.Name + "-net"], item.Name);
            await AssertJet(rust[item.Name + "-jets"], homogeneous.EvaluateJet, item.Name + " homogeneous");
            await AssertJet(rust[item.Name + "-jets"], form.Spline.EvaluateJet, item.Name + " face support");
        }
    }

    [Test]
    public async Task Should_limit_the_angular_axis_and_allow_a_long_affine_profile_parameter()
    {
        var rust = (await ReadRust())["invalid"];
        (double Min, double Max)[] angular = [(0, 2 * Math.Tau), (0, double.PositiveInfinity), (double.NegativeInfinity, 0)];
        (double Min, double Max)[] profile = [(1, 0), (1, 1), (double.NaN, 1), (0, double.PositiveInfinity)];
        var index = 0;
        foreach (var first in new[] { false, true })
        {
            var revolution = new PlacedRevolutionSurface3d(Line, default, Z, default, first);
            var label = new RevolutionFaceLabel(revolution);
            var form = SurfaceSplineForm.Create(label, Order((0, Math.Tau), (0, 10), first));
            await Assert.That(form.Spline.Evaluate(first ? 10 : 0, first ? 0 : 10)).IsEqualTo(new Point3d(2, 0, 10));
            foreach (var range in angular)
            {
                Func<SurfaceSplineForm> build = () => SurfaceSplineForm.Create(label, Order(range, (0, 10), first));
                await Assert.That(rust[index++]).IsEqualTo(0d);
                await Assert.That(build).Throws<ArgumentException>();
            }
            foreach (var range in profile)
            {
                Func<SurfaceSplineForm> build = () => SurfaceSplineForm.Create(label, Order((0, Math.Tau), range, first));
                await Assert.That(rust[index++]).IsEqualTo(0d);
                await Assert.That(build).Throws<ArgumentException>();
            }
        }
        Action onAxis = () => new PlacedRevolutionSurface3d(new LineSegment3d(default, new(0, 0, 1)), default, Z, default)
            .ToHomogeneousSplineForm(new(0, 0, 1, 1));
        await Assert.That(onAxis).Throws<ArgumentException>();
        Action outside = () => SurfaceSplineForm.Create(new RevolutionFaceLabel(Cases().First(item => item.Name == "rational-u").Revolution),
            new(-.65, 2.9, .7, 6.5));
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_use_tolerance_to_snap_quarter_lines_for_identity_placement()
    {
        var reference = (await ReadRust())["snap"];
        var stored = Transform3d.FromRowVectorMatrix([1, 0, 0, .25, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
        var placements = new[] { Transform3d.Identity, stored, Placement };
        for (var i = 0; i < placements.Length; i++)
        {
            var label = new RevolutionFaceLabel(new(Line, default, Z, placements[i]));
            var form = SurfaceSplineForm.Create(label, new(.1, 0, Math.PI / 2 + 1e-8, 1), 1e-6);
            await GeometryAssert.Close(form.ModeledDomain.Max.X, reference[2 * i], "mapped end");
            await Assert.That(form.Spline.DomainU.End).IsEqualTo(reference[2 * i + 1]);
        }
    }

    [Test]
    public async Task Should_preserve_homogeneous_profile_controls_until_projection()
    {
        var rust = await ReadRust();
        var domain = new Bounds2d(0, .1, 2, .9);
        var signed = new HomogeneousBSplineCurve(2,
            [new(new(2, 0, 0), 1), new(new(-.5, -.2, -.3), -.2), new(new(3, 0, 2), 1)], [0, 0, 0, 1, 1, 1]);
        var revolution = new PlacedRevolutionSurface3d(signed, default, Z, default);
        var (spline, modeled) = revolution.ToHomogeneousSplineForm(domain);
        await AssertNet(spline, modeled, rust["signed-net"], "signed");
        await AssertJet(rust["signed-jets"], spline.EvaluateJet, "signed");
        Action face = () => SurfaceSplineForm.Create(new RevolutionFaceLabel(revolution), domain);
        await Assert.That(face).Throws<ArgumentException>();

        var zero = new HomogeneousBSplineCurve(2,
            [new(new(2, 0, 0), 1), new(new(.4, 1.3, .7), 0), new(new(3, 0, 2), 1)], [0, 0, 0, 1, 1, 1]);
        var placed = new PlacedRevolutionSurface3d(zero, default, Z, Placement);
        var (zeroForm, _) = placed.ToHomogeneousSplineForm(domain);
        await Assert.That(rust["profile-kinds"][2]).IsEqualTo(0d);
        await Assert.That(zeroForm.ControlPoints[1].Weight).IsEqualTo(0);
        await Assert.That(zeroForm.ControlPoints[1].Numerator != default).IsTrue();
        var u = ConicSplineForm.ParameterAtAngle(.65);
        var actual = zeroForm.EvaluateJet(u, .4);
        var expected = placed.EvaluateWithDerivatives(.65, .4);
        await GeometryAssert.Close(Distance(actual.Position, expected.Point), 0, "zero-weight point");
        await GeometryAssert.Close(Distance(Divide(actual.DerivativeU, AngleRate(u)), expected.DerivativeU), 0, "zero-weight angular jet");
        await GeometryAssert.Close(Distance(actual.DerivativeV, expected.DerivativeV), 0, "zero-weight profile jet");

        var negative = new HomogeneousBSplineCurve(1, [new(new(-2, 0, 0), -1), new(new(-2, 0, -2), -1)], [0, 0, 1, 1]);
        var negativeRevolution = new PlacedRevolutionSurface3d(negative, default, Z, default);
        var (negativeForm, _) = negativeRevolution.ToHomogeneousSplineForm(domain);
        var positiveFace = SurfaceSplineForm.Create(new RevolutionFaceLabel(negativeRevolution), domain);
        await Assert.That(negativeForm.ControlPoints[0].Weight).IsLessThan(0);
        await Assert.That(positiveFace.Spline.Weights[0]).IsGreaterThan(0);
        await GeometryAssert.Close(Distance(positiveFace.Spline.Evaluate(u, .4), negativeForm.Evaluate(u, .4)),
            0, "common weight sign normalization");
    }

    [Test]
    public async Task Should_exchange_placed_revolution_labels_and_trimmed_faces()
    {
        var nativeProfileKinds = (await ReadRust())["profile-kinds"];
        var conicCases = Cases().Where(item => item.Revolution.Profile is Circle3d or Ellipse3d).ToArray();
        for (var i = 0; i < conicCases.Length; i++)
        {
            var item = conicCases[i];
            await Assert.That(nativeProfileKinds[i]).IsEqualTo(0d);
            var original = JsonSerializer.Serialize(SurfaceConverter.ToRecord(item.Revolution));
            var restored = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(original)!);
            await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(original);
            var form = SurfaceSplineForm.Create(new RevolutionFaceLabel((PlacedRevolutionSurface3d)restored), item.Domain);
            await ImportPatch(form);
        }

        var scale = new Transform3d(new(4, -1, 2), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 3));
        var cylinder = new PlacedRevolutionSurface3d(Line, default, Z, scale, profileParameterFirst: true);
        var patch = SurfaceSplineForm.Create(new RevolutionFaceLabel(cylinder), new(0, -.35, 2, .42));
        var (body, record) = await ImportPatch(patch);
        await GeometryAssert.Close(body.GetSurfaceArea(relativeTolerance: 1e-10), 4 * (.42 + .35) * 6, "placed patch area");
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        foreach (var point in mesh.Vertices)
            await GeometryAssert.Close(double.Hypot(point.X - 4, point.Y + 1), 4, "placed cylinder mesh");
    }

    private static async Task<(Brep Body, BrepRecord Record)> ImportPatch(SurfaceSplineForm form)
    {
        var u = form.ModeledDomain.U;
        var v = form.ModeledDomain.V;
        var sections = new[]
        {
            form.CreateIsoTrimAtV(v.Min), form.CreateIsoTrimAtU(u.Max),
            form.CreateIsoTrimAtV(v.Max), form.CreateIsoTrimAtU(u.Min),
        };
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(4);
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        (int Start, int End)[] ends = [(0, 1), (1, 2), (3, 2), (0, 3)];
        for (var i = 0; i < sections.Length; i++)
        {
            var (curve, trim) = sections[i];
            var portable = new SplineCurveRecord(curve.Degree, [.. curve.ControlPoints.ToArray().Select(Coordinates)], [.. curve.Knots], [.. curve.Weights]);
            edges.Add(new(portable, curve.DomainStart, curve.DomainEnd, ends[i].Start, ends[i].End, false, null));
            trims.Add(new(i, null, i >= 2, UvCurveConverter.ToRecord(trim)));
            var middle = (curve.DomainStart + curve.DomainEnd) / 2;
            var uv = trim.Evaluate(middle);
            await GeometryAssert.Close(Distance(curve.Evaluate(middle), form.Spline.Evaluate(uv.X, uv.Y)), 0, "iso trim lift");
        }
        var face = BrepConverter.CreateAnalyticFace(form, [0]);
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [Vertex(u.Min, v.Min), Vertex(u.Max, v.Min), Vertex(u.Max, v.Max), Vertex(u.Min, v.Max)],
            edges.MoveToImmutable(), [new(trims.MoveToImmutable())], [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        return (body, record);

        VertexRecord Vertex(double s, double t) => new(Coordinates(form.Spline.Evaluate(s, t)), null);
    }

    private static (string Name, PlacedRevolutionSurface3d Revolution, Bounds2d Domain)[] Cases()
    {
        var weighted = new HomogeneousBSplineCurve(2,
            [new(new(.95, .25, .1), 1), new(new(1.3, .26, .975), .65), new(new(3.64, 1.82, 3.9), 1.3), new(new(3, -.1, 4), 1)],
            [3, 3, 3, 5, 7, 7, 7]);
        var unclamped = BSplineCurve.FromControlNet(2, [new(1, 0, 0), new(2, 1, 1), new(3, 1.5, 2), new(4, 2, 3)], [-2, -1, 0, 1, 2, 3, 4]);
        return
        [
            ("long-u", new(Line, default, Z, default), new(0, 0, Math.Tau, 10)),
            ("long-v", new(Line, default, Z, default, true), new(0, 0, 10, Math.Tau)),
            ("rational-u", new(weighted, Origin, Axis, Placement), new(-.65, 3.25, .7, 6.5)),
            ("rational-v", new(weighted, Origin, Axis, Placement, true), new(3.25, -.65, 6.5, .7)),
            ("unclamped", new(unclamped, Origin, Axis, Placement, true), new(.1, 1, 1.9, 2.4)),
            ("circle", new(new Circle3d(Meridian, .6), default, Z, Placement, true), new(-.4, -.6, .8, .8)),
            ("ellipse", new(new Ellipse3d(Meridian, .8, 1.2), default, Z, Placement), new(-.6, 1, .8, 6.5)),
        ];
    }

    private static Bounds2d Order((double Min, double Max) angle, (double Min, double Max) profile, bool first) =>
        first ? new(profile.Min, angle.Min, profile.Max, angle.Max) : new(angle.Min, profile.Min, angle.Max, profile.Max);

    private static async Task AssertNet(HomogeneousBSplineSurface spline, Bounds2d domain, double[] values, string name)
    {
        double[] bounds = [domain.Min.X, domain.Max.X, domain.Min.Y, domain.Max.Y];
        for (var i = 0; i < bounds.Length; i++)
            await GeometryAssert.Close(bounds[i], values[i], name + " modeled bounds");
        await Assert.That(spline.KnotsU.Length).IsEqualTo((int)values[4]);
        await Assert.That(spline.KnotsV.Length).IsEqualTo((int)values[5]);
        var offset = 6;
        foreach (var knot in spline.KnotsU.ToArray().Concat(spline.KnotsV.ToArray()))
            await GeometryAssert.Close(knot, values[offset++], name + " expanded knot");
        foreach (var control in spline.ControlPoints.ToArray())
        {
            await AssertVector(control.Numerator, values, offset, name + " homogeneous numerator");
            await GeometryAssert.Close(control.Weight, values[offset + 3], name + " homogeneous weight");
            offset += 4;
        }
        await Assert.That(offset).IsEqualTo(values.Length);
    }

    private static async Task AssertJet(double[] samples, Func<double, double, SplineKnotSide, SplineKnotSide, SurfaceDerivatives3d> at, string name)
    {
        for (var offset = 0; offset < samples.Length; offset += 20)
        {
            var jet = at(samples[offset], samples[offset + 1], SplineKnotSide.Right, SplineKnotSide.Right);
            await AssertVector(new(jet.Position.X, jet.Position.Y, jet.Position.Z), samples, offset + 2, name + " point");
            await AssertVector(jet.DerivativeU, samples, offset + 5, name + " U partial");
            await AssertVector(jet.DerivativeV, samples, offset + 8, name + " V partial");
            await AssertVector(jet.DerivativeUU, samples, offset + 11, name + " UU partial");
            await AssertVector(jet.DerivativeUV, samples, offset + 14, name + " UV partial");
            await AssertVector(jet.DerivativeVV, samples, offset + 17, name + " VV partial");
        }
    }

    private static async Task AssertVector(Vector3d result, double[] samples, int index, string name)
    {
        await GeometryAssert.Close(result.X, samples[index], name + " X");
        await GeometryAssert.Close(result.Y, samples[index + 1], name + " Y");
        await GeometryAssert.Close(result.Z, samples[index + 2], name + " Z");
    }

    private static double AngleRate(double parameter)
    {
        var k = Math.Tan(Math.PI / 8);
        var phase = k * (2 * (parameter - Math.Floor(parameter)) - 1);
        return 4 * k / (1 + phase * phase);
    }

    private static Coordinate3 Coordinates(Point3d point) => new(point.X, point.Y, point.Z);
    private static Vector3d Divide(Vector3d vector, double scale) => new(vector.X / scale, vector.Y / scale, vector.Z / scale);
    private static double Distance(Point3d a, Point3d b) => Distance(new Vector3d(a.X, a.Y, a.Z), new Vector3d(b.X, b.Y, b.Z));
    private static double Distance(Vector3d a, Vector3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("placed_revolution_forms", "TEDTOOLKIT_PLACED_REVOLUTION_FORMS_SOLIDCORE_REFERENCE");
}
