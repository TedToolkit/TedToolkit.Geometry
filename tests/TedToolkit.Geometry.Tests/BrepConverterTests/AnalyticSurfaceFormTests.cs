using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class AnalyticSurfaceFormTests
{
    private static readonly Frame3d Tilted = CreateFrame(new(1.5, -2, .75),
        new(Math.Sqrt(.5), Math.Sqrt(.5), 0), new(-.6 * Math.Sqrt(.5), .6 * Math.Sqrt(.5), .8));
    private static readonly Frame3d Axis = CreateFrame(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0));
    private static readonly TorusFaceLabel PartialTorus = new(Axis, 5, 1.5, 0);
    private static readonly Bounds2d Partial = new(.3, -2.9, 1.2, 2);
    private static readonly Bounds2d Winding = new(-.35, -.25, 2.3 * Math.Tau, 1.75);

    [Test]
    public async Task Should_match_native_control_nets_and_surface_derivatives()
    {
        var rust = await ReadRust();
        var regular = Regular();
        (string Name, SurfaceSplineForm Form)[] forms =
        [
            .. regular.Select(item => (item.Name, SurfaceSplineForm.Create(item.Label, item.Domain))),
            ("torus-own", SurfaceSplineForm.CreateOnOwnArcs(PartialTorus, Partial, 1e-3)),
            ("torus-own-whole", SurfaceSplineForm.CreateOnOwnArcs(PartialTorus, new(.3, -Math.PI / 2, 1.2, 3 * Math.PI / 2), 1e-3)),
            ("cylinder-wound", SurfaceSplineForm.CreateWound(regular[0].Label, Winding)),
            ("cone-wound", SurfaceSplineForm.CreateWound(regular[1].Label, Winding)),
            ("spindle", SurfaceSplineForm.Create(new TorusFaceLabel(Tilted, 1, 2, .4), new(-.2, 1.7, .8, 2.7))),
            ("limiting-cone", SurfaceSplineForm.Create(new ConeFaceLabel(Tilted, 2, 0), new(-.1, 0, .9, 3))),
        ];
        foreach (var (name, form) in forms)
        {
            await AssertNet(form, rust[name + "-net"], name);
            var jets = rust[name + "-jets"];
            for (var offset = 0; offset < jets.Length; offset += 20)
            {
                var jet = form.Spline.EvaluateJet(jets[offset], jets[offset + 1]);
                await AssertPoint(jet.Position, jets, offset + 2, name + " point");
                await AssertVector(jet.DerivativeU, jets, offset + 5, name + " U partial");
                await AssertVector(jet.DerivativeV, jets, offset + 8, name + " V partial");
                await AssertVector(jet.DerivativeUU, jets, offset + 11, name + " UU partial");
                await AssertVector(jet.DerivativeUV, jets, offset + 14, name + " UV partial");
                await AssertVector(jet.DerivativeVV, jets, offset + 17, name + " VV partial");
            }
        }
    }

    [Test]
    public async Task Should_match_analytic_points_normals_and_principal_curvatures()
    {
        foreach (var item in Regular())
        {
            var form = SurfaceSplineForm.Create(item.Label, item.Domain);
            var domain = form.ModeledDomain;
            for (var i = 0; i < 24; i++)
                for (var j = 0; j < 24; j++)
                {
                    var u = domain.Min.X + domain.Width * (i + .317) / 24;
                    var v = domain.Min.Y + domain.Height * (j + .618) / 24;
                    var uv = form.ToAnalyticParameters(new(u, v));
                    var jet = form.Spline.EvaluateJet(u, v);
                    var expected = item.Analytic.Evaluate(uv.X, uv.Y);
                    var error = Distance(jet.Position, expected);
                    await Assert.That(error).IsLessThanOrEqualTo(8e-14).Because(item.Name + " on the analytic surface");
                    await Assert.That(jet.TryGetCurvature(out var shape)).IsTrue().Because(item.Name + " regular frame");
                    var (normal, first, second) = AnalyticShape(item.Label, uv);
                    await Assert.That(Distance(shape.Normal, normal)).IsLessThanOrEqualTo(8e-14).Because(item.Name + " normal");
                    const double curvatureTolerance = 1e-11;
                    await Assert.That(Math.Abs(shape.MaximumPrincipalCurvature - Math.Max(first, second)))
                        .IsLessThanOrEqualTo(curvatureTolerance).Because(item.Name + " maximum curvature");
                    await Assert.That(Math.Abs(shape.MinimumPrincipalCurvature - Math.Min(first, second)))
                        .IsLessThanOrEqualTo(curvatureTolerance).Because(item.Name + " minimum curvature");
                }
            for (var i = 0; i < 9; i++)
                for (var j = 0; j < 9; j++)
                {
                    var u = item.Domain.Min.X + item.Domain.Width * (i + .317) / 9;
                    var v = item.Domain.Min.Y + item.Domain.Height * (j + .618) / 9;
                    var mapped = form.ToSplineParameters(new(u, v));
                    await Assert.That(Distance(form.Spline.Evaluate(mapped.X, mapped.Y), item.Analytic.Evaluate(u, v)))
                        .IsLessThanOrEqualTo(8e-14).Because(item.Name + " mapped analytic coordinates");
                }
        }
    }

    [Test]
    public async Task Should_keep_an_open_torus_tube_open_on_its_own_arcs()
    {
        var grid = SurfaceSplineForm.Create(PartialTorus, Partial);
        var own = SurfaceSplineForm.CreateOnOwnArcs(PartialTorus, Partial, 1e-3);
        await Assert.That(grid.Spline.DomainV).IsEqualTo((-2d, 2d));
        await Assert.That(own.Spline.DomainV).IsEqualTo((0d, 4d));
        await Assert.That(own.ModeledDomain.Min.Y).IsGreaterThan(0);
        await Assert.That(own.ModeledDomain.Max.Y).IsLessThan(4);
        var (first, last) = (own.Spline.Evaluate(own.ModeledDomain.Min.X, 0), own.Spline.Evaluate(own.ModeledDomain.Min.X, 4));
        await Assert.That(Distance(first, last)).IsGreaterThan(.1);
        var analytic = new TorusSurface3d(Axis, 5, 1.5);
        foreach (var a in new[] { Partial.Min.X, Partial.Max.X })
            foreach (var b in new[] { Partial.Min.Y, Partial.Max.Y })
            {
                var uv = own.ToSplineParameters(new(a, b));
                await GeometryAssert.Close(Distance(own.Spline.Evaluate(uv.X, uv.Y), analytic.Evaluate(a, b)), 0, "own arc corner");
            }
        for (var i = 0; i <= 8; i++)
            for (var j = 0; j <= 12; j++)
            {
                var u = own.ModeledDomain.Min.X + own.ModeledDomain.Width * i / 8;
                var point = Axis.ToLocal(own.Spline.Evaluate(u, 4d * j / 12));
                await GeometryAssert.Close(double.Hypot(double.Hypot(point.X, point.Y) - 5, point.Z), 1.5, "torus tube radius");
            }
    }

    [Test]
    public async Task Should_reject_invalid_charts_and_preserve_whole_turn_rounding()
    {
        var rust = await ReadRust();
        (double Min, double Max)[] bad =
        [
            (0, 2 * Math.Tau), (0, Math.Tau * (1 + 2e-9)), (0, double.PositiveInfinity), (double.NegativeInfinity, 0),
            (-double.MaxValue, double.MaxValue), (double.NaN, 1), (0, double.NaN), (1, 1), (1, 0),
        ];
        var invalid = 0;
        var turns = 0;
        foreach (var item in Regular())
        {
            var domain = item.Domain;
            for (var axis = 0; axis < (item.Label is TorusFaceLabel ? 2 : 1); axis++)
                foreach (var (min, max) in bad)
                {
                    var changed = axis == 0 ? new Bounds2d(min, domain.Min.Y, max, domain.Max.Y)
                                            : new Bounds2d(domain.Min.X, min, domain.Max.X, max);
                    Func<SurfaceSplineForm>[] calls =
                    [
                        () => SurfaceSplineForm.Create(item.Label, changed),
                        () => SurfaceSplineForm.Create(item.Label, changed, 1e-6),
                        () => SurfaceSplineForm.CreateOnOwnArcs(item.Label, changed, 1e-6),
                    ];
                    foreach (var call in calls)
                    {
                        await Assert.That(rust["invalid"][invalid++]).IsEqualTo(0d);
                        await Assert.That(call).Throws<ArgumentException>();
                    }
                }
            var whole = new Bounds2d(0, domain.Min.Y, Math.Tau, domain.Max.Y);
            var expected = SurfaceSplineForm.Create(item.Label, whole);
            var expectedOwn = SurfaceSplineForm.CreateOnOwnArcs(item.Label, whole);
            foreach (var width in new[] { Math.Tau * (1 - .5e-9), Math.Tau, Math.Tau * (1 + .5e-9) })
            {
                var changed = new Bounds2d(0, domain.Min.Y, width, domain.Max.Y);
                await Assert.That(rust["turns"][turns++]).IsEqualTo(1d);
                await AssertSameForm(SurfaceSplineForm.Create(item.Label, changed), expected);
                await Assert.That(rust["turns"][turns++]).IsEqualTo(1d);
                await AssertSameForm(SurfaceSplineForm.CreateOnOwnArcs(item.Label, changed), expectedOwn);
            }
        }
        for (var i = 0; i < 2; i++)
        {
            var near = SurfaceSplineForm.Create(new CylinderFaceLabel(Tilted, 5), new(.1, -1, Math.PI / 2 + 1e-8, 2), i == 0 ? 0 : 1e-6);
            var observed = rust["snap"];
            await GeometryAssert.Close(near.ModeledDomain.Min.X, observed[3 * i], "snap start");
            await GeometryAssert.Close(near.ModeledDomain.Max.X, observed[3 * i + 1], "snap end");
            await Assert.That(near.Spline.DomainU.End).IsEqualTo(observed[3 * i + 2]);
        }
    }

    [Test]
    public async Task Should_keep_the_winding_on_an_unwrapped_surface_chart()
    {
        var cylinder = new CylinderFaceLabel(Tilted, 5);
        foreach (var label in new IBrepFaceLabel[] { cylinder, new ConeFaceLabel(Tilted, 4, .3) })
        {
            var form = SurfaceSplineForm.CreateWound(label, Winding);
            var first = form.ToSplineParameters(new(.02, .4));
            var next = form.ToSplineParameters(new(.02 + Math.Tau, .4));
            await GeometryAssert.Close(next.X - first.X, 4, "unwrapped turn");
            await GeometryAssert.Close(Distance(form.Spline.Evaluate(first.X, first.Y), form.Spline.Evaluate(next.X, next.Y)),
                0, "same spatial point after one turn");
            await Assert.That(form.Spline.ControlPointCountU).IsGreaterThan(9);
        }
        var wide = SurfaceSplineForm.CreateWound(cylinder, new(0, 0, 64 * Math.Tau, 1));
        await Assert.That(wide.Spline.DomainU).IsEqualTo((0d, 256d));
        await Assert.That(wide.Spline.ControlPointCountU).IsEqualTo(513);
        Action invalid = () => SurfaceSplineForm.CreateWound(cylinder, new(0, 0, 65 * Math.Tau, 1));
        await Assert.That(invalid).Throws<ArgumentException>();
        invalid = () => SurfaceSplineForm.CreateWound(new SphereFaceLabel(Tilted, 1), Winding);
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_exchange_a_cylinder_patch_with_exact_iso_trims()
    {
        const double r = 2;
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(default, r), new(-.35, -.25, .42, 1.75));
        var u = form.ModeledDomain.U;
        var v = form.ModeledDomain.V;
        var sections = new[]
        {
            form.CreateIsoTrimAtV(v.Min), form.CreateIsoTrimAtU(u.Max),
            form.CreateIsoTrimAtV(v.Max), form.CreateIsoTrimAtU(u.Min),
        };
        var rust = (await ReadRust())["trims"];
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(4);
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        (int Start, int End)[] vertices = [(0, 1), (1, 2), (3, 2), (0, 3)];
        for (var i = 0; i < sections.Length; i++)
        {
            var (curve, trim) = sections[i];
            var from = trim.ControlPoints[0];
            var to = trim.ControlPoints[1];
            double[] values = [.. trim.Knots, from.X, from.Y, to.X, to.Y];
            for (var entry = 0; entry < values.Length; entry++)
                await GeometryAssert.Close(values[entry], rust[i * 8 + entry], "native exact iso trim");
            var stored = new SplineCurveRecord(curve.Degree, [.. curve.ControlPoints.ToArray().Select(Coordinates)], [.. curve.Knots], [.. curve.Weights]);
            edges.Add(new(stored, curve.DomainStart, curve.DomainEnd, vertices[i].Start, vertices[i].End, false, null));
            trims.Add(new(i, null, i >= 2, UvCurveConverter.ToRecord(trim)));
        }
        var face = BrepConverter.CreateAnalyticFace(form, [0]);
        var (u0, u1, v0, v1) = (u.Min, u.Max, v.Min, v.Max);
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [Vertex(u0, v0), Vertex(u1, v0), Vertex(u1, v1), Vertex(u0, v1)],
            edges.MoveToImmutable(), [new(trims.MoveToImmutable())], [face], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(form.CheckParameterization(body.Faces[0].NurbsForm).Issues).IsEqualTo(AnalyticParameterizationIssues.None);
        foreach (var (curve, trim) in sections)
            foreach (var fraction in new[] { 0d, .2, .5, .8, 1 })
            {
                var t = fraction == 1 ? curve.DomainEnd : curve.DomainStart + fraction * (curve.DomainEnd - curve.DomainStart);
                var uv = trim.Evaluate(t);
                await GeometryAssert.Close(Distance(curve.Evaluate(t), form.Spline.Evaluate(uv.X, uv.Y)), 0, "trim lift");
            }
        await GeometryAssert.Close(body.GetSurfaceArea(relativeTolerance: 1e-10), r * (.42 + .35) * (v1 - v0), "cylindrical patch area");
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo(mesh.EdgeVertices[2].Length);
        foreach (var point in mesh.Vertices)
            await GeometryAssert.Close(double.Hypot(point.X, point.Y), r, "mesh stays on the cylinder");

        VertexRecord Vertex(double s, double t) => new(Coordinates(form.Spline.Evaluate(s, t)), null);
    }

    private static (string Name, IBrepFaceLabel Label, Bounds2d Domain, ISurface3d Analytic)[] Regular() =>
    [
        ("cylinder", new CylinderFaceLabel(Tilted, 5), new(.2, -4, 6.1, 9), new CylinderSurface3d(Tilted, 5)),
        ("cone", new ConeFaceLabel(Tilted, 4, .3), new(.1, -2, 4, 8), new ConeSurface3d(Tilted, 4, .3)),
        ("sphere", new SphereFaceLabel(Tilted, 7), new(.3, -1.3, 5.9, 1.2), new SphereSurface3d(Tilted, 7)),
        ("torus", new TorusFaceLabel(Tilted, 10, 3, .4), new(0, .1, 6.2, 6), new TorusSurface3d(Tilted, 10, 3, .4)),
    ];

    private static (Vector3d Normal, double First, double Second) AnalyticShape(IBrepFaceLabel label, Point2d uv)
    {
        var (su, cu) = Math.SinCos(uv.X);
        var (sv, cv) = Math.SinCos(uv.Y + (label is TorusFaceLabel torus ? torus.TubeStartRadians : 0));
        var coneAngle = label is ConeFaceLabel cone ? cone.HalfAngleRadians : 0;
        var (radial, axial, first, second) = label switch
        {
            CylinderFaceLabel cylinder => (1d, 0d, -1 / cylinder.Radius, 0d),
            ConeFaceLabel c => (Math.Cos(coneAngle), -Math.Sin(coneAngle), -Math.Cos(coneAngle) / (c.RadiusAtOrigin + uv.Y * Math.Tan(coneAngle)), 0d),
            SphereFaceLabel sphere => (cv, sv, -1 / sphere.Radius, -1 / sphere.Radius),
            TorusFaceLabel t => (cv, sv, -cv / (t.MajorRadius + t.MinorRadius * cv), -1 / t.MinorRadius),
            _ => throw new ArgumentOutOfRangeException(nameof(label)),
        };
        var local = Tilted.EvaluatePlane(new(radial * cu, radial * su));
        var direction = Tilted.ZAxis;
        return (new(local.X - Tilted.Origin.X + axial * direction.X, local.Y - Tilted.Origin.Y + axial * direction.Y,
            local.Z - Tilted.Origin.Z + axial * direction.Z), first, second);
    }

    private static async Task AssertNet(SurfaceSplineForm form, double[] net, string name)
    {
        var domain = form.ModeledDomain;
        var spline = form.Spline;
        double[] bounds = [domain.Min.X, domain.Max.X, domain.Min.Y, domain.Max.Y];
        for (var i = 0; i < bounds.Length; i++)
            await GeometryAssert.Close(bounds[i], net[i], name + " modeled domain");
        await Assert.That(spline.KnotsU.Length).IsEqualTo((int)net[4]);
        await Assert.That(spline.KnotsV.Length).IsEqualTo((int)net[5]);
        var index = 6;
        foreach (var knot in spline.KnotsU.ToArray().Concat(spline.KnotsV.ToArray()))
            await GeometryAssert.Close(knot, net[index++], name + " knot");
        for (var i = 0; i < spline.ControlPoints.Length; i++)
        {
            var point = spline.ControlPoints[i];
            var weight = spline.Weights[i];
            await AssertPoint(new(point.X * weight, point.Y * weight, point.Z * weight), net, index, name + " homogeneous control");
            await GeometryAssert.Close(weight, net[index + 3], name + " weight");
            index += 4;
        }
        await Assert.That(index).IsEqualTo(net.Length);
    }

    private static async Task AssertSameForm(SurfaceSplineForm actual, SurfaceSplineForm expected)
    {
        await Assert.That(actual.ModeledDomain).IsEqualTo(expected.ModeledDomain);
        await Assert.That(actual.Spline.KnotsU.SequenceEqual(expected.Spline.KnotsU)).IsTrue();
        await Assert.That(actual.Spline.KnotsV.SequenceEqual(expected.Spline.KnotsV)).IsTrue();
        await Assert.That(actual.Spline.ControlPoints.SequenceEqual(expected.Spline.ControlPoints)).IsTrue();
        await Assert.That(actual.Spline.Weights.SequenceEqual(expected.Spline.Weights)).IsTrue();
    }
    private static Frame3d CreateFrame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static Task AssertPoint(Point3d point, double[] values, int offset, string description) =>
        AssertVector(new(point.X, point.Y, point.Z), values, offset, description);

    private static async Task AssertVector(Vector3d vector, double[] values, int offset, string description)
    {
        await GeometryAssert.Close(vector.X, values[offset], description + " X");
        await GeometryAssert.Close(vector.Y, values[offset + 1], description + " Y");
        await GeometryAssert.Close(vector.Z, values[offset + 2], description + " Z");
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static double Distance(Vector3d a, Vector3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static Coordinate3 Coordinates(Point3d point) => new(point.X, point.Y, point.Z);
    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("analytic_surface_forms", "TEDTOOLKIT_ANALYTIC_SURFACE_FORMS_SOLIDCORE_REFERENCE");
}
