using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAnalyticFaceWriterTests
{
    private static readonly Frame3d Frame = Frame3d.FromEulerAngles(0, 0, 0, new(3, -1, 2));

    [Test]
    [Arguments("cylinder", "CYLINDRICAL_SURFACE")]
    [Arguments("cone", "CONICAL_SURFACE")]
    [Arguments("sphere", "SPHERICAL_SURFACE")]
    [Arguments("torus", "TOROIDAL_SURFACE")]
    public async Task Should_write_the_analytic_support_and_the_oriented_spatial_boundary(string kind, string entityName)
    {
        var reference = await SolidCoreReference.ReadObservations("step_analytic_faces",
            "TEDTOOLKIT_STEP_ANALYTIC_FACES_SOLIDCORE_REFERENCE");
        var (original, label) = SheetSupport(kind);
        var baselineSense = false;
        for (var slot = 0; slot <= 4; slot++)
        {
            var form = (slot & 2) == 0 ? original : original.ReverseV();
            if ((slot & 1) != 0)
                form = form.SwapUV();
            var source = Sheet(form, slot == 4 ? null : label);
            var (items, exchange) = Write(source);
            var face = exchange.Entities[items.Faces.Single()];
            var supportId = Referenced(face.Parameters[2]);
            var supportEntity = exchange.Entities[supportId];
            var reader = new StepGeometryReader(exchange);
            var support = reader.ReadSurface(supportId);
            var sense = face.Parameters[3].AsBoolean() == true;
            if (slot == 0)
                baselineSense = sense;
            var native = reference[slot == 4 ? $"{kind}-derived" : $"{kind}-{slot}"];
            await Assert.That(supportEntity.Name == entityName ? 1d : 0).IsEqualTo(native[0]);
            await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(4);
            await Assert.That((double)exchange.Entities.Values.Count(entity => entity.Name == "EDGE_CURVE")).IsEqualTo(native[2]);
            await Assert.That(sense != baselineSense ? 1d : 0).IsEqualTo(native[3]);

            var (point, du, dv) = form.EvaluateWithDerivatives(double.Lerp(form.DomainU.Start, form.DomainU.End, .5),
                double.Lerp(form.DomainV.Start, form.DomainV.End, .5));
            var (gap, outward) = Inspect(support, point);
            await Near(gap, 0);
            await Assert.That(sense).IsEqualTo(du.Cross(dv).Dot(outward) > 0);
            if (support is ConeSurface3d cone)
            {
                await Near(cone.HalfAngleRadians, Math.Atan(.5));
                await Near(cone.Frame.ZAxis.Z, -1);
            }

            var bound = exchange.Entities[References(face.Parameters[1]).Single()];
            var loop = exchange.Entities[Referenced(bound.Parameters[1])];
            var uses = References(loop.Parameters[1]).Select(reader.ReadEdgeUse).ToArray();
            for (var i = 0; i < uses.Length; i++)
            {
                var use = uses[i];
                await Assert.That(use.End.Id).IsEqualTo(uses[(i + 1) % uses.Length].Start.Id);
                var edge = use.Edge;
                for (var j = 0; j <= 8; j++)
                    await Near(Inspect(support, edge.Curve.Evaluate(edge.Interval.Evaluate(j / 8d))).Gap, 0);
                var associated = (StepSurfaceCurve)reader.ReadCurve(Referenced(exchange.Entities[edge.Id].Parameters[3]));
                var parameter = associated.Associations.OfType<StepParameterCurve>().Single(curve => curve.SurfaceId == supportId);
                var authored = source.Edges[i];
                var originalCurve = BrepConverter.ReadCurve(authored.Curve);
                for (var sample = 0; sample <= 64; sample += 8)
                {
                    var t = double.Lerp(authored.Start, authored.End, sample / 64d);
                    await Near(parameter.EvaluateOnSurface(sample).OffsetFrom(originalCurve.Evaluate(t)).Length, 0);
                }
            }
            var restored = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
            restored.ValidateTopology();
            await Near(BrepOperations.Measure(restored, 1e-9).SurfaceArea, AnalyticSheetArea(kind), 2e-7);
        }
    }

    [Test]
    public async Task Should_write_both_wall_seam_branches_and_keep_the_cap_rim_trims()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame, 3, 4));
        var (items, exchange) = Write(source);
        var reader = new StepGeometryReader(exchange);
        var curves = exchange.Entities.Values.Where(entity => entity.Name == "PCURVE").ToArray();
        await Assert.That(curves.Count(entity => exchange.Entities[Referenced(entity.Parameters[1])].Name == "B_SPLINE_SURFACE_WITH_KNOTS"))
            .IsEqualTo(2);
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "SURFACE_CURVE")).IsEqualTo(2);
        var seam = exchange.Entities.Values.Single(entity => entity.Name == "SEAM_CURVE");
        var edge = reader.ReadEdge(exchange.Entities.Values.Single(entity => entity.Name == "EDGE_CURVE" &&
            Referenced(entity.Parameters[3]) == seam.Id).Id);
        var branches = ((StepSurfaceCurve)reader.ReadCurve(seam.Id)).Associations.OfType<StepParameterCurve>().ToArray();
        await Assert.That(branches.Length).IsEqualTo(2);
        var wall = curves.Where(entity => exchange.Entities[Referenced(entity.Parameters[1])].Name == "CYLINDRICAL_SURFACE")
            .Select(entity => reader.ReadParameterCurve(entity.Id)).ToArray();
        var points = wall.Select(curve => Enumerable.Range(0, checked((int)(curve.DomainEnd - curve.DomainStart) + 1))
            .Select(i => curve.Evaluate(curve.DomainStart + i)).ToArray()).ToArray();
        var native = (await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE"))["export-model-cylinder-chart"];
        double[] observed = [wall.Length, points.Sum(curve => curve.Length),
            Math.Abs(branches[0].Evaluate(32).X - branches[1].Evaluate(32).X),
            points.Max(curve => curve.Max(point => point.X) - curve.Min(point => point.X)),
            points.SelectMany(curve => curve).Max(point => point.Y) - points.SelectMany(curve => curve).Min(point => point.Y)];
        for (var i = 0; i < observed.Length; i++)
            await Near(observed[i], native[i]);
        foreach (var branch in branches)
            for (var sample = 0; sample <= 64; sample += 8)
                await Near(branch.EvaluateOnSurface(sample).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(sample / 64d))).Length, 0);
        var restored = reader.ReadSolid(items.Solids.Single());
        var measured = BrepOperations.Measure(restored, 1e-9);
        await Near(measured.SurfaceArea, 42 * Math.PI, 2e-7);
        await Near(measured.Volume, 36 * Math.PI, 2e-7);
    }

    [Test]
    public async Task Should_keep_the_spline_and_its_four_pcurves_when_the_label_disagrees()
    {
        var (form, label) = SheetSupport("cylinder");
        var (items, exchange) = Write(Sheet(form, ((CylinderSurfaceRecord)label) with { Radius = 3.00001 }));
        var face = exchange.Entities[items.Faces.Single()];
        var support = Referenced(face.Parameters[2]);
        var reader = new StepGeometryReader(exchange);
        await Assert.That(reader.ReadSurface(support)).IsTypeOf<BSplineSurface>();
        var pcurves = exchange.Entities.Values.Where(entity => entity.Name == "PCURVE").ToArray();
        await Assert.That(pcurves.Length).IsEqualTo(4);
        foreach (var pcurve in pcurves)
            await Assert.That(Referenced(pcurve.Parameters[1])).IsEqualTo(support);
    }

    [Test]
    public async Task Should_keep_the_torus_chart_when_the_inner_radius_is_within_exchange_uncertainty()
    {
        const double major = 5;
        const double minor = 1.5;
        var form = SurfaceOfRevolution3d.CreateTorus(Frame, major, minor)
            .WithStepDomain(new Bounds2d(0, 0, 80, 100)).ToBSplineSurface();
        var label = SurfaceConverter.ToRecord(new TorusSurface3d(Frame, major, minor, 1));
        var source = Sheet(form, label);
        var export = StepPartWriter.Write([new(source, DistanceUncertaintyMillimeters: 4)]);
        var exchange = StepPart21.Parse(export.Text);
        var face = exchange.Entities[export.Bodies[0].Faces.Single()];
        await Assert.That(new StepGeometryReader(exchange).ReadSurface(Referenced(face.Parameters[2]))).IsTypeOf<BSplineSurface>();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(4);
    }

    [Test]
    public async Task Should_keep_a_perturbed_surface_with_circular_edges_in_its_spline_chart()
    {
        var (original, _) = SheetSupport("torus");
        var controls = original.ControlPoints.ToArray();
        var countV = original.KnotsV.Length - original.DegreeV - 1;
        controls[countV + 1] = controls[countV + 1].Along(new(0, 0, 1), .001);
        var form = BSplineSurface.CreateUnclamped(original.DegreeU, original.DegreeV, controls, original.KnotsU, original.KnotsV, original.Weights);
        var (items, exchange) = Write(Sheet(form, null));
        var face = exchange.Entities[items.Faces.Single()];
        await Assert.That(new StepGeometryReader(exchange).ReadSurface(Referenced(face.Parameters[2]))).IsTypeOf<BSplineSurface>();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(4);
    }

    private static (BSplineSurface Form, SurfaceRecord Label) SheetSupport(string kind)
    {
        var (revolution, support, v) = kind switch
        {
            "cylinder" => (SurfaceOfRevolution3d.CreateBoundedCylinder(Frame, 3, 4),
                (ISurface3d)new CylinderSurface3d(Frame, 3), new ParameterInterval(0, 4)),
            "cone" => (SurfaceOfRevolution3d.CreateCone(Frame, 3, 1, 4),
                new ConeSurface3d(Frame, 3, -Math.Atan(.5)), new ParameterInterval(0, 4)),
            "sphere" => (SurfaceOfRevolution3d.CreateSphere(Frame, 2), new SphereSurface3d(Frame, 2), new ParameterInterval(-60, 60)),
            "torus" => (SurfaceOfRevolution3d.CreateTorus(Frame, 5, 1.5),
                new TorusSurface3d(Frame, 5, 1.5, 1), new ParameterInterval(0, 270)),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        return (revolution.WithStepDomain(new(new(0, 270), v)).ToBSplineSurface(), SurfaceConverter.ToRecord(support));
    }

    private static double AnalyticSheetArea(string kind)
    {
        const double sweep = 1.5 * Math.PI;
        return sweep * (kind switch
        {
            "cylinder" => 3 * 4,
            "cone" => 2 * Math.Sqrt(20),
            "sphere" => 8 * Math.Sin(Math.PI / 3),
            "torus" => 1.5 * (5 * sweep - 1.5),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        });
    }

    internal static BrepRecord Sheet(BSplineSurface form, SurfaceRecord? label)
    {
        var (u0, u1) = form.DomainU;
        var (v0, v1) = form.DomainV;
        Point3d[] corners = [new(u0, v0, 0), new(u1, v0, 0), new(u1, v1, 0), new(u0, v1, 0)];
        BSplineCurve[] curves = [form.CreateIsoCurveAtV(v0), form.CreateIsoCurveAtU(u1),
            form.CreateIsoCurveAtV(v1).Reverse(), form.CreateIsoCurveAtU(u0).Reverse()];
        return new(BrepRecord.CurrentVersion,
            [.. corners.Select(uv => new VertexRecord(CoordinateConversion.Write(form.Evaluate(uv.X, uv.Y)), null))],
            [.. curves.Select((curve, i) => new EdgeRecord(BrepConverter.WriteCurve(curve), curve.DomainStart, curve.DomainEnd, i, (i + 1) % 4, false, null))],
            [new([.. corners.Select((uv, i) => new TrimRecord(i, null, false,
                BrepConverter.WriteCurve(new LineSegment3d(uv, corners[(i + 1) % 4]))))])],
            [new(SurfaceConverter.WriteSpline(form), [0], false, null) { SurfaceLabel = label }],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static (double Gap, Vector3d Outward) Inspect(ISurface3d support, Point3d point)
    {
        var frame = support switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            SphereSurface3d sphere => sphere.Frame,
            TorusSurface3d torus => torus.Frame,
            _ => throw new ArgumentException("Expected an analytic support.", nameof(support)),
        };
        var local = frame.ToLocal(point);
        var radius = Math.Sqrt(local.X * local.X + local.Y * local.Y);
        var radial = new Vector3d(local.X, local.Y, 0);
        var fromOrigin = point.OffsetFrom(frame.Origin);
        return support switch
        {
            CylinderSurface3d cylinder => (radius - cylinder.Radius, frame.ToWorld(radial)),
            ConeSurface3d cone => (radius - cone.RadiusAtOrigin - local.Z * Math.Tan(cone.HalfAngleRadians), frame.ToWorld(radial)),
            SphereSurface3d sphere => (fromOrigin.Length - sphere.Radius, fromOrigin),
            TorusSurface3d torus => InspectTube(fromOrigin.Subtract(frame.ToWorld(radial.Scale(torus.MajorRadius / radius))), torus.MinorRadius),
            _ => throw new ArgumentException("Expected an analytic support.", nameof(support)),
        };
    }

    private static (double Gap, Vector3d Outward) InspectTube(Vector3d radial, double minorRadius) =>
        (radial.Length - minorRadius, radial);

    private static (StepBrepItems Items, StepExchange Exchange) Write(BrepRecord source)
    {
        var writer = new StepPart21Writer();
        var items = new StepGeometryWriter(writer).AddBrep(source);
        return (items, StepPart21.Parse(writer.WriteFile("analytic-faces.stp", "AUTOMOTIVE_DESIGN")));
    }

    private static ulong Referenced(StepParameter parameter) => ((Reference)parameter).Id;

    private static IEnumerable<ulong> References(StepParameter parameter) => ((List)parameter).Items.Select(Referenced);

    private static async Task Near(double actual, double expected, double tolerance = 1e-10) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance).Because($"expected {expected:R}, measured {actual:R}");
}
