namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("step-tangent", "parabola", 0d, true, .5, .4)]
    [Arguments("step-clipped", "parabola", 0d, true, .6, .3)]
    [Arguments("step-out", "parabola", 0d, true, .63, .3)]
    [Arguments("step-two-held", "parabola", 0d, true, .4, .2)]
    [Arguments("step-held-and-clipped", "parabola", 0d, true, .6, .3)]
    [Arguments("step-crossing", "transverse", 0d, false, .5, .25)]
    [Arguments("step-unresolved", "transverse", 0d, false, .5, .25)]
    [Arguments("step-close-tangent", "plane", 1e-9, true, .5, .25)]
    public async Task Should_match_pinned_forward_steps_and_keep_held_coordinates_exact(string name, string kind, double height,
        bool tangent, double startV, double distance)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", 0, 0, false);
        var second = Patch(kind, 0, height, false);
        var along = name is "step-two-held" or "step-held-and-clipped";
        var limited = name is "step-clipped" or "step-out" or "step-held-and-clipped";
        var firstDomain = new Bounds2d(along ? .5 : 0, 0, 1, limited ? .63 : 1);
        var secondDomain = name == "step-two-held" ? firstDomain : Full;
        var direction = name == "step-unresolved" ? new Vector3d(1, 0, 0) : new Vector3d(along ? -.03 : 0, 1, 0);
        var mode = tangent ? SplineContactTraceMode.Tangent : SplineContactTraceMode.Crossing;

        var step = SurfaceIntersections.AdvanceSplineContact(first, firstDomain, second, secondDomain, new(.5, startV),
            new(.5, startV), direction, distance, mode);

        await Assert.That((int)step.Status).IsEqualTo((int)native[0]);
        await Assert.That(step.Contact.HasValue).IsEqualTo(native.Length > 1);
        if (step.Contact is not { } contact)
            return;
        await AssertContact(contact, native, 1);
        if (limited)
            await Assert.That(contact.Sample.FirstParameters.Y).IsEqualTo(.63);
        if (along)
            await Assert.That(contact.Sample.FirstParameters.X).IsEqualTo(.5);
        if (name == "step-two-held")
            await Assert.That(contact.Sample.SecondParameters.X).IsEqualTo(.5);
    }

    [Test]
    [Arguments("probe-tangent-line", "parabola", 0d, 0d, true)]
    [Arguments("probe-tangent-saddle", "saddle", 0d, 0d, true)]
    [Arguments("probe-crossing-saddle", "saddle", 0d, 0d, false)]
    [Arguments("probe-parallel-miss", "plane", 0d, 1e-9, false)]
    [Arguments("probe-transverse", "transverse", 0d, 0d, false)]
    [Arguments("probe-translated", "transverse", 1e6, 0d, false)]
    [Arguments("probe-coincident-corner", "plane", 0d, 0d, true)]
    [Arguments("probe-singular", "collapsed", 0d, 0d, false)]
    public async Task Should_match_pinned_direction_clusters_and_coincidence(string name, string kind, double translation,
        double height, bool tangent)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", translation, 0, false);
        var second = Patch(kind, translation, height, false);
        var uv = name switch { "probe-singular" => new Point2d(.5, 0), "probe-coincident-corner" => default, _ => new(.5, .5) };
        var mode = tangent ? SplineContactTraceMode.Tangent : SplineContactTraceMode.Crossing;

        var probe = SurfaceIntersections.ProbeSplineContactDirections(first, Full, second, Full, uv, uv, mode);

        await Assert.That(probe.IsLocallyCoincident).IsEqualTo(native[0] < 0);
        await Assert.That(probe.Directions.Length).IsEqualTo(Math.Max(0, (int)native[0]));
        var directions = probe.Directions.ToArray();
        for (var i = 1; i < native.Length; i += 3)
        {
            var d = new Vector3d(native[i], native[i + 1], native[i + 2]);
            await Assert.That(directions.Any(a => a.Dot(d) >= 1 - 1e-12)).IsTrue();
        }
    }

    [Test]
    [Arguments("march-line", "parabola", true, .5)]
    [Arguments("march-ring", "ring", true, .75)]
    [Arguments("march-known-junction", "saddle", false, .25)]
    [Arguments("march-discovered-junction", "saddle", false, .26)]
    public async Task Should_match_pinned_open_closed_and_junction_marches(string name, string kind, bool tangent, double u)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", 0, 0, false);
        var second = Patch(kind, 0, 0, false);
        var mode = tangent ? SplineContactTraceMode.Tangent : SplineContactTraceMode.Crossing;
        Point3d[] known = name == "march-known-junction" ? [default] : [];
        var direction = tangent ? new Vector3d(0, 1, 0) : new(1, 0, 0);

        var trace = SurfaceIntersections.TraceSplineContact(first, Full, second, Full, new(u, .5), new(u, .5), direction, mode,
            knownJunctions: known);

        var points = trace.Samples.ToArray();
        await Assert.That(trace.End).IsEqualTo(native[0] == 1 ? SplineContactTraceEnd.Closed : SplineContactTraceEnd.Boundary);
        await Assert.That(points.Length).IsGreaterThan(5);
        await AssertContact(points[^1], native, 4);
        await Assert.That(points.Skip(1).Any(point => point.Sample.Point.OffsetFrom(default).Length <= 1e-10)).IsEqualTo(native[2] == 1);
        await Assert.That(trace.Junctions.Length).IsEqualTo((int)native[3] - known.Length);
        var distance = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var sample = points[i].Sample;
            var a = first.Evaluate(sample.FirstParameters.X, sample.FirstParameters.Y);
            var b = second.Evaluate(sample.SecondParameters.X, sample.SecondParameters.Y);
            await Assert.That(a.OffsetFrom(b).Length).IsLessThanOrEqualTo(Tolerance / 10);
            if (i > 0)
                distance += sample.Point.OffsetFrom(points[i - 1].Sample.Point).Length;
        }
        if (native[0] == 1)
        {
            await Assert.That(points[0]).IsEqualTo(points[^1]);
            await Assert.That(distance).IsEqualTo(Math.PI).Within(.005);
        }
    }

    [Test]
    public async Task Should_honor_cancellation_and_reject_nonfinite_trace_inputs()
    {
        var first = Patch("plane", 0, 0, false);
        var second = Patch("parabola", 0, 0, false);
        var center = new Point2d(.5, .5);
        await Assert.That(() => SurfaceIntersections.ProbeSplineContactDirections(first, Full, second, Full,
            center, center, SplineContactTraceMode.Tangent, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => SurfaceIntersections.AdvanceSplineContact(first, Full, second, Full,
            center, new(double.NaN, .5), new(0, 1, 0), .2, SplineContactTraceMode.Tangent)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.TraceSplineContact(first, Full, second, Full,
            center, center, new(0, 1, 0), SplineContactTraceMode.Tangent, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task AssertContact(SplineTangentContact contact, double[] native, int offset)
    {
        var site = contact.Sample;
        var p = new Point3d(native[offset], native[offset + 1], native[offset + 2]);
        await Assert.That(site.Point.OffsetFrom(p).Length).IsLessThanOrEqualTo(5e-9);
        await Assert.That(site.FirstParameters.DistanceTo(new(native[offset + 3], native[offset + 4]))).IsLessThanOrEqualTo(5e-9);
        await Assert.That(site.SecondParameters.DistanceTo(new(native[offset + 5], native[offset + 6]))).IsLessThanOrEqualTo(5e-9);
        await Assert.That(contact.SurfaceGap).IsEqualTo(native[offset + 7]).Within(1e-10);
    }
}
