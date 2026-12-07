using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepGeometryWriterTests
{
    [Test]
    [Arguments("circle", false)]
    [Arguments("ellipse", false)]
    [Arguments("spline", false)]
    [Arguments("rational", true)]
    [Arguments("segment", true)]
    [Arguments("polyline", true)]
    public async Task Should_write_placed_revolutions_with_their_parameter_map(string profileKind, bool profileFirst)
    {
        var source = new PlacedRevolutionSurface3d(RevolutionProfile(profileKind), default, new(0, 0, 1),
            profileKind is "circle" or "ellipse"
                ? new(new(2, 3, 4), new(0, 2, 0), new(0, 0, 2), new(2, 0, 0))
                : MirroredRevolutionPlacement(),
            profileFirst);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source, out var map);
        var exchange = Parse(data);
        await Assert.That(exchange.Entities[id].Name).IsEqualTo("SURFACE_OF_REVOLUTION");
        var restored = (PlacedRevolutionSurface3d)new StepGeometryReader(exchange).ReadSurface(id);
        await Assert.That(restored.ProfileParameterFirst).IsFalse();
        await Assert.That(restored.ProfileDomain).IsEqualTo(source.ProfileDomain);

        var rust = await ReadRust("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        var samples = rust[$"placed-{profileKind}"];
        await Assert.That(map.SourceU).IsEqualTo(new Vector2d(samples[0], samples[2]));
        await Assert.That(map.SourceV).IsEqualTo(new Vector2d(samples[1], samples[3]));
        await Assert.That(map.Determinant).IsEqualTo(profileKind == "spline" ? -1d : 1d);
        for (var i = 4; i < samples.Length; i += 5)
        {
            var (u, v) = (samples[i], samples[i + 1]);
            var uv = map.Map(new(u, v));
            var (point, du, dv) = restored.EvaluateWithDerivatives(uv.X, uv.Y);
            await Near(point.OffsetFrom(default), VectorAt(samples, i + 2));
            var (expected, expectedU, expectedV) = source.EvaluateWithDerivatives(u, v);
            await Near(point.OffsetFrom(expected), default);
            await Near(du.Scale(map.SourceU.X).Add(dv.Scale(map.SourceU.Y)), expectedU);
            await Near(du.Scale(map.SourceV.X).Add(dv.Scale(map.SourceV.Y)), expectedV);
            var period = Math.Tau;
            var wrapped = map.Map(profileFirst ? new(u, v + period) : new(u + period, v));
            await Near(restored.Evaluate(wrapped.X, wrapped.Y).OffsetFrom(point), default);
        }

        if (profileKind == "rational")
        {
            var controls = (BSplineCurve)restored.Profile;
            await Assert.That(controls.Weights.ToArray()).IsEquivalentTo(new[] { 1d, .75, 1d });
        }
    }

    /// <summary>Writes a major-first ellipse and maps the surface and its pcurve through the profile phase shift.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_write_a_minor_first_ellipse_revolution_with_its_profile_offset(bool profileFirst, bool reflected)
    {
        var archived = (Ellipse3d)Fixture("step_faceted").ReadCurve(952);
        await Assert.That(Frame3d.TryCreate(archived.Center, archived.Frame.YAxis.Scale(-1), archived.Frame.XAxis,
            out var minorFirst)).IsTrue();
        var profile = new Ellipse3d(minorFirst, archived.YRadius, archived.XRadius);
        var placement = reflected
            ? new Transform3d(new(2, -1, 4), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2))
            : Transform3d.Identity;
        var surface = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1), placement, profileFirst);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var id = writer.AddSurface(surface, out var map);

        var q0 = Chart(.2, .3);
        var q1 = Chart(.9, 1.1);
        var q2 = Chart(2.1, 1.6);
        var trim = new HomogeneousBSplineCurve2d(2,
            [new(new(q0.X, q0.Y), 1), new(new(2 * q1.X, 2 * q1.Y), 2), new(new(q2.X, q2.Y), 1)],
            [0, 0, 0, 1, 1, 1]);
        var trimId = writer.AddParameterCurve(surface, trim);
        var exchange = Parse(data);
        var revolution = exchange.Entities[id];
        await Assert.That(revolution.Name).IsEqualTo("SURFACE_OF_REVOLUTION");
        var writtenEllipse = exchange.Entities[((StepParameter.Reference)revolution.Parameters[1]).Id];
        await Assert.That(writtenEllipse.Name).IsEqualTo("ELLIPSE");
        var scale = reflected ? 2d : 1d;
        await Assert.That(((StepParameter.Real)writtenEllipse.Parameters[2]).Value).IsEqualTo(archived.XRadius * scale);
        await Assert.That(((StepParameter.Real)writtenEllipse.Parameters[3]).Value).IsEqualTo(archived.YRadius * scale);

        var turn = reflected ? -1d : 1d;
        await Assert.That(map.SourceU).IsEqualTo(profileFirst ? new Vector2d(0, 1) : new Vector2d(turn, 0));
        await Assert.That(map.SourceV).IsEqualTo(profileFirst ? new Vector2d(turn, 0) : new Vector2d(0, 1));
        await Assert.That(map.Determinant).IsEqualTo(profileFirst ? -turn : turn);
        await Assert.That(map.Map(default)).IsEqualTo(new Point2d(0, -Math.PI / 2));

        var reader = new StepGeometryReader(exchange);
        var restored = (PlacedRevolutionSurface3d)reader.ReadSurface(id);
        var restoredTrim = reader.ReadParameterCurve(trimId);
        await Assert.That(restoredTrim.SurfaceId).IsEqualTo(id);
        var restoredSpline = (BSplineCurve)restoredTrim.EmbeddedCurve;
        await Assert.That(restoredSpline.Weights.ToArray()).IsEquivalentTo(new[] { 1d, 2d, 1d });
        for (var i = 0; i <= 32; i++)
        {
            var t = i / 32d;
            var side = i == 32 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var uv = trim.Evaluate(t, side);
            var expectedUv = map.Map(uv);
            var actualUv = restoredTrim.Evaluate(t, side);
            await Assert.That(actualUv.DistanceTo(expectedUv)).IsLessThan(1e-12);
            var (expected, expectedU, expectedV) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var (point, du, dv) = restored.EvaluateWithDerivatives(expectedUv.X, expectedUv.Y);
            await Near(point.OffsetFrom(expected), default);
            await Near(restoredTrim.EvaluateOnSurface(t, side).OffsetFrom(expected), default);
            await Near(du.Scale(map.SourceU.X).Add(dv.Scale(map.SourceU.Y)), expectedU);
            await Near(du.Scale(map.SourceV.X).Add(dv.Scale(map.SourceV.Y)), expectedV);
        }

        Point2d Chart(double parameter, double angle) => profileFirst ? new(parameter, angle) : new(angle, parameter);
    }

    [Test]
    [Arguments(0, "spline", 2, 1, 3)]
    [Arguments(1, "spline", 2, 0, 0)]
    [Arguments(2, "spline", 4, 0, 3)]
    [Arguments(3, "circle", 2, 0, 3)]
    public async Task Should_match_native_refusals_for_unrepresentable_placed_revolutions(int index, string profileKind,
        double transverse, double shear, double axial)
    {
        var placement = new Transform3d(new(2, -1, 4), new(-2, 0, 0), new(0, transverse, 0), new(shear, 0, axial));
        var source = new PlacedRevolutionSurface3d(RevolutionProfile(profileKind), default, new(0, 0, 1), placement);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var rust = await ReadRust("step_sweeps", "TEDTOOLKIT_STEP_SWEEPS_SOLIDCORE_REFERENCE");
        await Assert.That(rust["placed-errors"][index]).IsEqualTo(1d);
        await Assert.That(() => writer.AddSurface(source)).Throws<NotSupportedException>();
        await Assert.That(data.Count).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reverse_offset_distance_when_the_written_placed_revolution_reverses_uv_orientation()
    {
        var mirrored = new Transform3d(new(2, -1, 4), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var basis = new PlacedRevolutionSurface3d(RevolutionProfile("circle"), default, new(0, 0, 1), mirrored);
        var source = new OffsetSurface3d(basis, .75);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddSurface(source, out var map);
        var restored = (StepOffsetSurface)new StepGeometryReader(Parse(data)).ReadSurface(id);
        await Assert.That(map.Determinant).IsEqualTo(-1d);
        await Assert.That(restored.Distance).IsEqualTo(-.75d);
        var uv = map.Map(new(.7, .8));
        var (point, du, dv) = restored.EvaluateWithDerivatives(uv.X, uv.Y);
        var (expected, expectedU, expectedV) = source.EvaluateWithDerivatives(.7, .8);
        await Near(point.OffsetFrom(expected), default);
        await Near(du.Scale(-1), expectedU);
        await Near(dv, expectedV);
    }

    private static Transform3d MirroredRevolutionPlacement() => new(new(2, -1, 4), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 3));

    private static ICurve3d RevolutionProfile(string kind)
    {
        Point3d[] points = [new(3, 0, -1), new(4, 0, .5), new(2, 0, 2)];
        double[] knots = [-1, -1, -1, 2, 2, 2];
        switch (kind)
        {
            case "circle" or "ellipse":
                Frame3d.TryCreate(new(5, 0, 0), new(1, 0, 0), new(0, 0, 1), out var frame);
                return kind == "circle" ? new Circle3d(frame, 2) : new Ellipse3d(frame, 2, 1.5);
            case "spline":
                return new BSplineCurve(2, points, knots);
            case "rational":
                return new HomogeneousBSplineCurve(2,
                    [new(new(3, 0, -1), 1), new(new(3, 0, .375), .75), new(new(2, 0, 2), 1)], knots);
            case "segment":
                return new LineSegment3d(points[0], points[2]);
            case "polyline":
                return new Polyline3d(points);
            default:
                throw new ArgumentOutOfRangeException(nameof(kind));
        }
    }
}
