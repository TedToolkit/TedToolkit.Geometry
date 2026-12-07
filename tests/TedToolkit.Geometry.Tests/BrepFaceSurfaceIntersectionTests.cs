namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceSurfaceIntersectionTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d CrossingToolDomain = new(-1, -1, 5, 1);
    private static readonly PlanarSurface3d CrossingTool = new(new(3, 0, 0), new(0, 1, 0), new(0, 0, 1));
    private static readonly PlanarSurface3d BasePlane = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("affine", -1, 5)]
    [Arguments("short", .5, 2.5)]
    [Arguments("away", 7, 8)]
    public async Task Should_keep_only_the_affine_section_in_both_rectangles(string name, double low, double high)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(BasePlane, new(0, 0, 6, 4));
        var reference = (await CurvatureSampleReference.Read())[$"face-tool-{name}"];
        var result = body.IntersectFaceSurface(Face, CrossingTool, new(low, -1, high, 1));
        var sections = result.Sections.ToArray();
        await Assert.That(sections.Length).IsEqualTo((int)reference[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        if (sections is [{ } section])
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Crossing);
            await CompareEndpoints(section, reference, 1);
            await CheckPairedLifts(body, CrossingTool, section);
        }
    }

    [Test]
    [Arguments("hole")]
    [Arguments("recovered")]
    [Arguments("spline-tool")]
    public async Task Should_clip_the_native_support_section_to_the_outer_loop_and_hole(string name)
    {
        var body = HoledFace(name == "recovered");
        var toolSpline = CrossingTool.CreatePatch(new(0, -1, 4, 1)).Reparameterize(new(2, -3, 4, 3));
        var result = name == "spline-tool"
            ? body.IntersectFaceSurface(Face, toolSpline, toolSpline.ActiveSurfaceBounds)
            : body.IntersectFaceSurface(Face, CrossingTool, CrossingToolDomain);
        var reference = (await CurvatureSampleReference.Read())[$"face-tool-{name}"];
        var nativeLine = new LineSegment3d(ReadPoint(reference, 1), ReadPoint(reference, 13));
        var sections = result.Sections.ToArray().OrderBy(section => EndsY(section).Min).ToArray();
        await Assert.That(sections.Length).IsEqualTo(2);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(nativeLine.Start.OffsetFrom(nativeLine.End).Length).IsEqualTo(4).Within(1e-8);
        await Assert.That(reference[16]).IsEqualTo(1);
        await Assert.That(reference[17]).IsEqualTo(1);
        var intervals = sections.Select(EndsY).ToArray();
        await Assert.That(intervals[0].Min).IsEqualTo(0).Within(1e-8);
        await Assert.That(intervals[0].Max).IsEqualTo(1).Within(1e-8);
        await Assert.That(intervals[1].Min).IsEqualTo(3).Within(1e-8);
        await Assert.That(intervals[1].Max).IsEqualTo(4).Within(1e-8);
        foreach (var section in sections)
        {
            await CheckPairedLifts(body, name == "spline-tool" ? toolSpline : CrossingTool, section);
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1 })
            {
                var sectionPoint = Evaluate(section.Curve, fraction);
                await Assert.That(nativeLine.Contains(sectionPoint, 1e-8, out _, out _)).IsTrue();
            }
        }
        if (name == "recovered")
            await Assert.That(body.GetLoop(new(0)).GetTrim(0).ParameterCurve).IsNull();
    }

    [Test]
    [Arguments("saddle", .5)]
    [Arguments("corner-contact", 1)]
    public async Task Should_retain_curved_branches_and_degenerate_boundary_contacts(string name, double height)
    {
        var body = Saddle();
        var tool = new PlanarSurface3d(new(0, 0, height), new(1, 0, 0), new(0, 1, 0));
        var result = body.IntersectFaceSurface(Face, tool, new(-2, -2, 2, 2));
        var reference = (await CurvatureSampleReference.Read())[$"face-tool-{name}"];
        await Assert.That(reference[0]).IsEqualTo(2);
        var sections = result.Sections.ToArray();
        var points = result.Points.ToArray();
        if (name == "corner-contact")
        {
            await Assert.That(sections.Length).IsEqualTo(0);
            await Assert.That(points.Length).IsEqualTo(2);
            for (var i = 0; i < 2; i++)
            {
                var expected = ReadPoint(reference, 1 + 18 * i);
                var point = points.Single(p => p.Point.OffsetFrom(expected).Length < 1e-8);
                var facePoint = body.GetFace(Face).Surface.Evaluate(point.FirstParameters.X, point.FirstParameters.Y);
                var toolPoint = tool.Evaluate(point.SecondParameters.X, point.SecondParameters.Y);
                await Assert.That(facePoint.OffsetFrom(toolPoint).Length).IsLessThan(1e-9);
            }
            return;
        }

        await Assert.That(sections.Length).IsEqualTo(2);
        await Assert.That(points.Length).IsEqualTo(0);
        for (var i = 0; i < 2; i++)
        {
            var at = 1 + 18 * i;
            var x = ReadPoint(reference, at).X;
            var section = sections.Single(item => Math.Sign(Evaluate(item.Curve, .5).X) == Math.Sign(x));
            await CompareEndpoints(section, reference, at);
            await CheckPairedLifts(body, tool, section);
            for (var sample = 0; sample <= 4; sample++)
            {
                var point = Evaluate(section.Curve, sample / 4d);
                await Assert.That(point.Z).IsEqualTo(height).Within(1e-7);
                await Assert.That(point.X * point.Y).IsEqualTo(height).Within(2e-6);
            }
        }
    }

    [Test]
    [Arguments(false, 22)]
    [Arguments(true, 28)]
    public async Task Should_trace_coplanar_region_boundaries_once_including_the_hole(bool useWholeFace, double perimeter)
    {
        var body = HoledFace(omitTrim: false);
        var domain = useWholeFace ? new Bounds2d(0, 0, 6, 4) : new(1, .5, 5, 3.5);
        var result = body.IntersectFaceSurface(Face, BasePlane, domain);
        var sections = result.Sections.ToArray();
        await Assert.That(sections.Length).IsEqualTo(8);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        var length = 0d;
        foreach (var section in sections)
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckPairedLifts(body, BasePlane, section);
            length += Evaluate(section.Curve, 0).OffsetFrom(Evaluate(section.Curve, 1)).Length;
        }
        await Assert.That(length).IsEqualTo(perimeter).Within(1e-8);
    }

    [Test]
    public async Task Should_keep_both_uv_curves_for_an_independent_nonlinear_tool()
    {
        var body = Saddle();
        var tool = new BSplineSurface(1, 1, [new(-1, -1, -1.3), new(-1, 1, -1.3), new(1, -1, -1.3), new(1, 1, 2.7)],
            [2, 2, 4, 4], [-3, -3, 3, 3]);
        var hit = body.IntersectFaceSurface(Face, tool, tool.ActiveSurfaceBounds);
        var row = (await CurvatureSampleReference.Read())["face-tool-two-saddles"];
        await Assert.That(row[0]).IsEqualTo(1);
        await Assert.That(hit.Sections.Length).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var section = hit.Sections[0];
        await CompareEndpoints(section, row, 1);
        await CheckPairedLifts(body, tool, section);
        var middle = Evaluate(section.Curve, .5);
        await Assert.That(middle.X + middle.Y).IsEqualTo(.3).Within(1e-7);
        await Assert.That(middle.Z).IsEqualTo(middle.X * middle.Y).Within(1e-6);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_trace_the_boundary_of_a_coincident_nonlinear_chart(bool cropped)
    {
        var body = Saddle();
        var tool = body.GetFace(Face).Surface.SwapUV().ReverseU();
        var domain = cropped ? new Bounds2d(.2, .3, .75, .85) : Unit;
        var result = body.IntersectFaceSurface(Face, tool, domain);
        var sections = result.Sections.ToArray();
        await Assert.That(sections.Length).IsEqualTo(4);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        foreach (var section in sections)
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckPairedLifts(body, tool, section);
            var uv = section.ToolParameters.Evaluate((section.ToolParameters.DomainStart + section.ToolParameters.DomainEnd) / 2);
            var point = new Point2d(uv.X, uv.Y);
            await Assert.That(domain.Contains(point, 1e-10)).IsTrue();
            await Assert.That(Math.Min(Math.Min(Math.Abs(uv.X - domain.Min.X), Math.Abs(uv.X - domain.Max.X)),
                Math.Min(Math.Abs(uv.Y - domain.Min.Y), Math.Abs(uv.Y - domain.Max.Y)))).IsLessThan(1e-10);
        }
    }

    [Test]
    public async Task Should_validate_domains_and_propagate_cancellation()
    {
        var body = Saddle();
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        Action cancel = () => body.IntersectFaceSurface(Face, CrossingTool, CrossingToolDomain, cancellationToken: canceled.Token);
        await Assert.That(cancel).Throws<OperationCanceledException>();
        Action outside = () => body.IntersectFaceSurface(Face, body.GetFace(Face).Surface, new(0, 0, 2, 2));
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CompareEndpoints(BrepFaceSurfaceSection section, double[] reference, int at)
    {
        var expectedStart = ReadPoint(reference, at);
        var expectedEnd = ReadPoint(reference, at + 12);
        var start = Evaluate(section.Curve, 0);
        var end = Evaluate(section.Curve, 1);
        var same = start.OffsetFrom(expectedStart).Length + end.OffsetFrom(expectedEnd).Length;
        var reverse = start.OffsetFrom(expectedEnd).Length + end.OffsetFrom(expectedStart).Length;
        await Assert.That(Math.Min(same, reverse)).IsLessThan(5e-6);
    }

    private static async Task CheckPairedLifts(Brep body, ISurface3d tool, BrepFaceSurfaceSection section)
    {
        var face = body.GetFace(Face).Surface;
        var range = new ParameterInterval(section.Curve.DomainStart, section.Curve.DomainEnd);
        await Assert.That(section.FaceParameters.DomainStart).IsEqualTo(range.Min);
        await Assert.That(section.ToolParameters.DomainStart).IsEqualTo(range.Min);
        await Assert.That(section.FaceParameters.DomainEnd).IsEqualTo(range.Max);
        await Assert.That(section.ToolParameters.DomainEnd).IsEqualTo(range.Max);
        for (var i = 0; i <= 8; i++)
        {
            var t = range.Evaluate(i / 8d);
            var point = section.Curve.Evaluate(t);
            var a = section.FaceParameters.Evaluate(t);
            var b = section.ToolParameters.Evaluate(t);
            var uv = face.ActiveSurfaceBounds.Clamp(new(a.X, a.Y));
            var onFace = face.Evaluate(uv.X, uv.Y);
            var onTool = tool.Evaluate(b.X, b.Y);
            await Assert.That(onFace.OffsetFrom(point).Length).IsLessThan(1e-6);
            await Assert.That(onTool.OffsetFrom(point).Length).IsLessThan(1e-6);
        }
    }

    private static Point3d ReadPoint(double[] row, int at) => new(row[at], row[at + 1], row[at + 2]);

    private static Point3d Evaluate(ICurve3d curve, double fraction) =>
        curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, fraction));

    private static ParameterInterval EndsY(BrepFaceSurfaceSection section) => new(Evaluate(section.Curve, 0).Y, Evaluate(section.Curve, 1).Y);

    private static Brep Saddle() => BrepPrimitives.CreateRectangularSplineSheet(
        new BSplineSurface(1, 1, [new(-1, -1, 1), new(-1, 1, -1), new(1, -1, -1), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]), label: null);

    private static Brep HoledFace(bool omitTrim)
    {
        Point3d[] corners = [new(0, 0, 0), new(6, 0, 0), new(6, 4, 0), new(0, 4, 0),
            new(2, 1, 0), new(2, 3, 0), new(4, 3, 0), new(4, 1, 0)];
        var edges = new BrepEdge[8];
        var uses = new BrepEdgeUse[8];
        for (var i = 0; i < corners.Length; i++)
        {
            var next = i / 4 * 4 + (i + 1) % 4;
            var a = corners[i];
            var b = corners[next];
            edges[i] = new(new LineSegment3d(a, b), new(0, 1), new(i), new(next));
            uses[i] = new(new(i), false, omitTrim && i < 4 ? null! :
                new LineSegment3d(new(a.X / 6, a.Y / 4, 0), new(b.X / 6, b.Y / 4, 0)));
        }
        var support = new PlanarSurface3d(default, new(6, 0, 0), new(0, 4, 0)).CreatePatch(Unit);
        return new(corners.Select(p => new BrepVertex(p)).ToArray(), edges, [new(uses[..4]), new(uses[4..])],
            [new(support, [new(0), new(1)])], [], []);
    }
}
