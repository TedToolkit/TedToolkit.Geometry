using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepGeometryWriterTests
{
    [Test]
    [Arguments(30, "LINE")]
    [Arguments(31, "CIRCLE")]
    [Arguments(32, "ELLIPSE")]
    [Arguments(33, "HYPERBOLA")]
    [Arguments(34, "PARABOLA")]
    public async Task Should_write_an_analytic_curve_and_keep_its_parameters(int sourceId, string name)
    {
        var source = Fixture("step_analytic", 10).ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var id = writer.AddCurve(source);
        await Assert.That(writer.AddCurve(source)).IsEqualTo(id);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Name).IsEqualTo(name);
        var restored = new StepGeometryReader(exchange).ReadCurve(id);
        var rust = await ReadRust("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");
        await CompareCurve(source, restored, rust[$"written-curve-{sourceId}"]);
    }

    [Test]
    [Arguments(35, "PLANE")]
    [Arguments(36, "CYLINDRICAL_SURFACE")]
    [Arguments(37, "CONICAL_SURFACE")]
    [Arguments(38, "SPHERICAL_SURFACE")]
    [Arguments(39, "TOROIDAL_SURFACE")]
    public async Task Should_write_an_analytic_surface_on_its_original_step_frame(int sourceId, string name)
    {
        var source = Fixture("step_analytic", 10).ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Name).IsEqualTo(name);
        var restored = new StepGeometryReader(exchange).ReadSurface(id);
        var rust = await ReadRust("step_exchange", "TEDTOOLKIT_STEP_EXCHANGE_SOLIDCORE_REFERENCE");
        await CompareSurface(source, restored, rust[$"written-surface-{sourceId}"]);
    }

    [Test]
    [Arguments(20)]
    [Arguments(21)]
    [Arguments(22)]
    [Arguments(23)]
    [Arguments(24)]
    [Arguments(25)]
    [Arguments(26)]
    public async Task Should_write_spline_and_polyline_curves_with_explicit_control_data(int sourceId)
    {
        var source = Fixture("step_splines").ReadCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddCurve(source);
        var restored = new StepGeometryReader(Parse(data)).ReadCurve(id);
        await Assert.That(restored.GetType()).IsEqualTo(source.GetType());
        if (source is BSplineCurve before && restored is BSplineCurve after)
        {
            await Assert.That(after.Degree).IsEqualTo(before.Degree);
            await Assert.That(after.Knots.SequenceEqual(before.Knots)).IsTrue();
            await Assert.That(after.Weights.SequenceEqual(before.Weights)).IsTrue();
            await Assert.That(after.ControlPoints.SequenceEqual(before.ControlPoints)).IsTrue();
        }
        var rewritten = new StepPart21Writer();
        new StepGeometryWriter(rewritten).AddCurve(restored);
        await Assert.That(rewritten.WriteData()).IsEqualTo(data.WriteData());

        var rust = await ReadRust("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");
        await CompareCurve(source, restored, rust[$"written-curve-{sourceId}"]);
    }

    [Test]
    [Arguments(40)]
    [Arguments(41)]
    [Arguments(42)]
    [Arguments(43)]
    [Arguments(44)]
    [Arguments(45)]
    public async Task Should_write_a_surface_control_grid_and_keep_its_two_knot_axes(int sourceId)
    {
        var source = Fixture("step_splines").ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source);
        var restored = new StepGeometryReader(Parse(data)).ReadSurface(id);
        await Assert.That(restored.GetType()).IsEqualTo(source.GetType());
        var rewritten = new StepPart21Writer();
        new StepGeometryWriter(rewritten).AddSurface(restored);
        await Assert.That(rewritten.WriteData()).IsEqualTo(data.WriteData());

        var rust = await ReadRust("step_splines", "TEDTOOLKIT_STEP_SPLINES_SOLIDCORE_REFERENCE");
        await CompareSurface(source, restored, rust[$"written-surface-{sourceId}"]);
        if (sourceId == 45)
        {
            var left = restored.Evaluate(.999999, .5);
            var right = restored.Evaluate(1.000001, .5);
            await Assert.That(left.OffsetFrom(right).Length).IsGreaterThan(1d);
        }
    }

    [Test]
    [Arguments(50)]
    [Arguments(51)]
    [Arguments(52)]
    [Arguments(53)]
    [Arguments(54)]
    [Arguments(55)]
    [Arguments(58)]
    public async Task Should_write_toroidal_geometry_and_keep_its_signed_radius_and_hint(int sourceId)
    {
        var source = Fixture("step_instances").ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source);
        var restored = new StepGeometryReader(Parse(data)).ReadSurface(id);
        await Assert.That(restored.GetType()).IsEqualTo(source.GetType());
        if (source is ToroidalSurface3d before && restored is ToroidalSurface3d after)
        {
            await Assert.That(after.MajorRadius).IsEqualTo(before.MajorRadius);
            await Assert.That(after.MinorRadius).IsEqualTo(before.MinorRadius);
            await Assert.That(after.SelectOuter).IsEqualTo(before.SelectOuter);
        }
        var rust = await ReadRust("step_instances", "TEDTOOLKIT_STEP_INSTANCES_SOLIDCORE_REFERENCE");
        await CompareSurface(source, restored, rust[$"written-surface-{sourceId}"]);
    }

    [Test]
    [Arguments(10, "SURFACE_OF_REVOLUTION")]
    [Arguments(13, "SURFACE_OF_LINEAR_EXTRUSION")]
    [Arguments(18, "SURFACE_OF_REVOLUTION")]
    [Arguments(19, "SURFACE_OF_LINEAR_EXTRUSION")]
    [Arguments(21, "SURFACE_OF_LINEAR_EXTRUSION")]
    public async Task Should_write_an_identity_placed_sweep_with_the_same_profile_and_speed(int sourceId, string name)
    {
        var source = Fixture("step_sweeps").ReadSurface((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Name).IsEqualTo(name);
        var restored = new StepGeometryReader(exchange).ReadSurface(id);
        var rust = await ReadRust("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        await CompareSurface(source, restored, rust[$"written-surface-{sourceId}"]);
    }

    [Test]
    public async Task Should_share_a_frame_and_keep_a_finite_segments_parameter_interval()
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var frame = writer.AddFrame(Frame3d.Identity);
        var circle = writer.AddCurve(new Circle3d(Frame3d.Identity, 2));
        var cylinder = writer.AddSurface(new CylinderSurface3d(Frame3d.Identity, 2));
        var segment = new LineSegment3d(new(1, 2, 3), new(4, 6, 3));
        var edge = writer.AddCurve(segment);
        var exchange = Parse(data);
        var restored = new StepGeometryReader(exchange).ReadCurve(edge);
        await Assert.That(exchange.Entities[circle].Parameters[1]).IsEqualTo(new StepParameter.Reference(frame));
        await Assert.That(exchange.Entities[cylinder].Parameters[1]).IsEqualTo(new StepParameter.Reference(frame));
        await Assert.That(exchange.Entities[edge].Name).IsEqualTo("TRIMMED_CURVE");
        await Assert.That(restored.DomainStart).IsEqualTo(0d);
        await Assert.That(restored.DomainEnd).IsEqualTo(1d);
        await Near(restored.Evaluate(.4).OffsetFrom(segment.Evaluate(.4)), default);
        await Near(restored.EvaluateJet(.4, SplineKnotSide.Right).FirstDerivative, new(3, 4, 0));
    }

    [Test]
    public async Task Should_keep_the_phase_of_a_ring_torus_and_the_orientation_of_a_skew_plane()
    {
        Frame3d.TryCreate(new(2, 3, 4), new(0, 1, 0), new(0, 0, 1), out var frame);
        var torus = new TorusSurface3d(frame, 5, 2, .3);
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(1, 3, 0));
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var torusId = writer.AddSurface(torus);
        var planeId = writer.AddSurface(plane, out var planeMap);
        var exchange = Parse(data);
        var reader = new StepGeometryReader(exchange);
        await Assert.That(exchange.Entities[torusId].Name).IsEqualTo("SURFACE_OF_REVOLUTION");
        var (point, du, dv) = torus.EvaluateWithDerivatives(.8, -.6);
        var (actual, tangentU, tangentV) = reader.ReadSurface(torusId).EvaluateWithDerivatives(.8, -.6);
        await Near(actual.OffsetFrom(point), default);
        await Near(tangentU, du);
        await Near(tangentV, dv);
        var normalized = (PlanarSurface3d)reader.ReadSurface(planeId);
        await Assert.That(normalized.Origin).IsEqualTo(plane.Origin);
        var coordinates = planeMap.Map(new(2, 4));
        await Assert.That(coordinates).IsEqualTo(new Point2d(8, 12));
        await Near(normalized.Evaluate(coordinates.X, coordinates.Y).OffsetFrom(plane.Evaluate(2, 4)), default);
        await Near(normalized.AxisU.Cross(normalized.AxisV), new(0, 0, 1));
    }

    [Test]
    public async Task Should_infer_conservative_curve_flags_and_reject_nonpositive_homogeneous_weights()
    {
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var closed = new BSplineCurve(2, [new(0, 0, 0), new(1, 2, 0), new(0, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var straight = new BSplineCurve(1, [new(0, 0, 0), new(2, 0, 0)], [0, 0, 1, 1]);
        var idClosed = writer.AddCurve(closed);
        var idStraight = writer.AddCurve(straight);
        var invalid = new HomogeneousBSplineCurve(1, [new(new(0, 0, 0), 1), new(new(1, 0, 0), -1)], [0, 0, 1, 1]);
        var count = data.Count;
        Action add = () => writer.AddCurve(invalid);
        await Assert.That(add).Throws<NotSupportedException>();
        await Assert.That(data.Count).IsEqualTo(count);

        var exchange = Parse(data);
        await Assert.That(exchange.Entities[idClosed].Parameters[4]).IsEqualTo(new StepParameter.Enumeration("T"));
        await Assert.That(exchange.Entities[idClosed].Parameters[5]).IsEqualTo(new StepParameter.Enumeration("U"));
        await Assert.That(exchange.Entities[idStraight].Parameters[4]).IsEqualTo(new StepParameter.Enumeration("F"));
        await Assert.That(exchange.Entities[idStraight].Parameters[5]).IsEqualTo(new StepParameter.Enumeration("F"));
    }

    private static StepGeometryReader Fixture(string name, ulong? context = null) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", $"{name}.stp"))), context);

    private static StepExchange Parse(StepPart21Writer data) => StepPart21.Parse(data.WriteFile("geometry.stp", "AUTOMOTIVE_DESIGN"));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust(string fixture, string variable) =>
        SolidCoreReference.ReadObservations(fixture, variable);

    private static async Task CompareCurve(ICurve3d source, ICurve3d restored, double[] samples)
    {
        for (var i = 0; i < samples.Length; i += 4)
        {
            var t = samples[i];
            var expected = source.EvaluateJet(t, EndSide(source, t));
            var actual = restored.EvaluateJet(t, EndSide(restored, t));
            await Near(actual.Position.OffsetFrom(default), VectorAt(samples, i + 1));
            await Near(actual.FirstDerivative, expected.FirstDerivative);
        }
    }

    private static async Task CompareSurface(ISurface3d source, ISurface3d restored, double[] samples)
    {
        for (var i = 0; i < samples.Length; i += 5)
        {
            var (u, v) = (samples[i], samples[i + 1]);
            var (_, du, dv) = source.EvaluateWithDerivatives(u, v);
            var (actual, tangentU, tangentV) = restored.EvaluateWithDerivatives(u, v);
            await Near(actual.OffsetFrom(default), VectorAt(samples, i + 2));
            await Near(tangentU, du);
            await Near(tangentV, dv);
        }
    }
    private static SplineKnotSide EndSide(ICurve3d curve, double parameter) =>
        parameter == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;

    private static Vector3d VectorAt(double[] values, int start) => new(values[start], values[start + 1], values[start + 2]);

    private static async Task Near(Vector3d actual, Vector3d expected) =>
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(1e-9 * Math.Max(1, expected.Length));
}
