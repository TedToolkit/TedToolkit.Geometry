using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintSectionEndFitTests
{
    private const double Tolerance = 1e-6;
    private static readonly BrepFaceId Face = new(0);
    private static readonly Point3d Corner = new(1, 1, 0);

    /// <summary>Preserves the analytic authoring data from sphere-plane discovery through classified face sections.</summary>
    [Test]
    public async Task Should_keep_the_circle_label_from_a_discovered_sphere_plane_section()
    {
        var sphere = BrepPrimitives.CreateSurfaceSheet(SurfaceSplineForm.Create(new SphereFaceLabel(Frame3d.Identity, 2),
            new Bounds2d(0, -Math.PI / 2, Math.Tau, Math.PI / 2)));
        var plane = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)),
            new Bounds2d(.25, .25, 2, 2));
        var graph = new ProtoTopologyManager(.05, Tolerance);

        var discovery = graph.IntersectFacePair((sphere, Face), (plane, Face), Tolerance);

        await Assert.That(discovery.Edges.Length).IsGreaterThan(0);
        foreach (var id in discovery.Edges.ToArray())
        {
            var edge = graph.GetEdge(id);
            var conic = edge.Definition!.Value.Conic;
            await Assert.That(conic.HasValue).IsTrue();
            var circle = (Circle3d)conic!.Value.ReadLabel((BSplineCurve)edge.Curve)!;
            await Assert.That(circle.Radius).IsEqualTo(Math.Sqrt(3)).Within(1e-12);
            await Assert.That(circle.Center).IsEqualTo(new Point3d(0, 0, 1));
        }
    }

    /// <summary>Matches the pinned analytic domain, direction, and original rational parameter of continued conics.</summary>
    [Test]
    [Arguments("circle-start", false)]
    [Arguments("circle-end", true)]
    [Arguments("circle-reversed-start", false)]
    [Arguments("circle-reversed-end", true)]
    [Arguments("circle-outside", false)]
    [Arguments("ellipse-end", true)]
    public async Task Should_continue_the_authored_conic_in_its_rational_parameter(string name, bool atEnd)
    {
        var native = await ReadReference();
        var (conic, input, parameter) = ReadConic(native[name + "-input"]);
        var labels = native[name + "-angles"];

        var output = conic.Continue(input, atEnd, parameter, out var changed);

        if (labels[0] == 0)
        {
            await Assert.That(output).IsNull();
            return;
        }
        await Assert.That(output).IsNotNull();
        await Assert.That(changed.Frame).IsEqualTo(conic.Frame);
        await Assert.That(changed.IsReversed).IsEqualTo(conic.IsReversed);
        await Assert.That(changed.Angles.Min * (180 / Math.PI)).IsEqualTo(labels[1]).Within(1e-11);
        await Assert.That(changed.Angles.Max * (180 / Math.PI)).IsEqualTo(labels[2]).Within(1e-11);
        var label = changed.ReadLabel(output!);
        if (conic.XRadius == conic.YRadius)
            await Assert.That(label is Circle3d { Radius: 2 }).IsTrue();
        else
            await Assert.That(label is Ellipse3d { XRadius: 3, YRadius: 1.5 }).IsTrue();
        await CheckNative(output!, native[name]);
        for (var i = 0; i <= 8; i++)
        {
            var station = double.Lerp(input.DomainStart, input.DomainEnd, i / 8d);
            await Assert.That(input.Evaluate(station).OffsetFrom(output!.Evaluate(station)).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Retains the conic label and both trim charts when a fitted section is imprinted and exchanged.</summary>
    [Test]
    [Arguments("circle-start", false)]
    [Arguments("ellipse-end", true)]
    public async Task Should_publish_the_continued_conic_with_matching_uv_parameters(string name, bool atEnd)
    {
        var native = await ReadReference();
        var (conic, input, _) = ReadConic(native[name + "-input"]);
        var expected = native[name];
        var start = new Point3d(expected[3], expected[4], expected[5]);
        var end = new Point3d(expected[^6], expected[^5], expected[^4]);
        var a = conic.Frame.DropToPlane(start);
        var b = conic.Frame.DropToPlane(end);
        var firstDomain = atEnd
            ? new Bounds2d(-4, a.Y, 4, b.Y)
            : new Bounds2d(b.X, -4, a.X, 4);
        var secondDomain = new Bounds2d(firstDomain.Min.Y, firstDomain.Min.X, firstDomain.Max.Y, firstDomain.Max.X);
        var first = BrepPrimitives.CreatePlanarRectangle(
            new PlanarSurface3d(conic.Frame.Origin, conic.Frame.XAxis, conic.Frame.YAxis), firstDomain);
        var second = BrepPrimitives.CreatePlanarRectangle(
            new PlanarSurface3d(conic.Frame.Origin, conic.Frame.YAxis, conic.Frame.XAxis), secondDomain);
        var graph = new ProtoTopologyManager(.05, Tolerance);
        var pointA = AddVertex(start);
        var pointB = AddVertex(end);
        var contacts = new ProtoEdgeSources(new(first, new(input.Evaluate(.5), 0, face: Face)),
            new(second, new(input.Evaluate(.5), 0, face: Face)));
        var section = new ProtoEdge(input, new(input.DomainStart, input.DomainEnd), pointA, pointB)
        {
            StartDefinition = 0,
            EndDefinition = 0,
            Definition = new(Tolerance, contacts, Project(false), Project(true)) { Conic = conic },
        };
        var id = graph.AddEdge(section);

        var (left, right) = graph.ImprintFaceSections(first, second, [id]);

        await CheckSide(left, false);
        await CheckSide(right, true);

        ProtoVertexId AddVertex(Point3d point)
        {
            var uv = conic.Frame.DropToPlane(point);
            var proto = graph.AddVertex(point, Tolerance);
            graph.AddDefinition(proto, new(point, Tolerance, Contact(first, uv, point), Contact(second, new(uv.Y, uv.X), point)));
            return proto;
        }

        static ProtoBoundaryContact Contact(Brep body, Point2d uv, Point3d point)
        {
            var id = body.ClassifyFaceUv(Face, uv, Tolerance).Edge!.Value;
            return new(body, body.ClosestPointOnEdge(id, point, 0)!.Value);
        }

        HomogeneousBSplineCurve2d Project(bool swap)
        {
            var controls = input.ControlPoints.ToArray();
            var weights = input.Weights;
            var uv = new HomogeneousPoint2d[controls.Length];
            for (var i = 0; i < uv.Length; i++)
            {
                var local = conic.Frame.DropToPlane(controls[i]);
                uv[i] = swap ? new(new(local.Y * weights[i], local.X * weights[i]), weights[i])
                    : new(new(local.X * weights[i], local.Y * weights[i]), weights[i]);
            }
            return new(input.Degree, uv, input.Knots);
        }

        async Task CheckSide(ProtoFaceSectionImprint imprint, bool isSecond)
        {
            var edgeId = imprint.Edges[(id, isSecond)];
            await CheckBody(imprint.Body, edgeId, expected);
            var record = BrepConverter.ToRecordWithRadialUses(imprint.Body);
            var restored = BrepConverter.ToKernel(record).GetEdge(edgeId);
            if (conic.XRadius == conic.YRadius)
                await Assert.That(restored.CurveLabel is Circle3d { Radius: 2 }).IsTrue();
            else
                await Assert.That(restored.CurveLabel is Ellipse3d { XRadius: 3, YRadius: 1.5 }).IsTrue();
            await CheckNative(restored.Curve, expected);
        }
    }

    [Test]
    [Arguments("cubic-start", false, -.04)]
    [Arguments("cubic-end", false, 3.04)]
    [Arguments("rational-start", true, -.025)]
    [Arguments("rational-end", true, 1.025)]
    public async Task Should_match_the_pinned_continuation_on_the_old_span_and_past_the_end(string name, bool rational,
        double parameter)
    {
        var source = rational ? new BSplineCurve(2, [new(0, 0, 0), new(1, 2, 0), new(3, 0, .5)],
                [0, 0, 0, 1, 1, 1], [1, .7, 1.4]) :
            new BSplineCurve(3, [new(0, 0, 0), new(1, 2, 0), new(2.5, 1, 1), new(3, -1, .5), new(4.5, .5, -1), new(5, 2, 0)],
                [0, 0, 0, 0, 1, 2, 3, 3, 3, 3]);
        var extended = source.ExtendToParameter(parameter);
        await CheckNative(extended, (await ReadReference())[name]);
        for (var i = 0; i <= 8; i++)
        {
            var station = double.Lerp(source.DomainStart, source.DomainEnd, i / 8d);
            await Assert.That(source.Evaluate(station).OffsetFrom(extended.Evaluate(station)).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Extends both sections to the vertices created by boundary splits and retains an analytic line after exchange.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_fit_both_operands_to_materialized_vertices(bool analytic, bool distinctDefinitions)
    {
        var (first, second) = Sheets(new Bounds2d(0, -.25, 1, 1.25));
        var manager = new ProtoTopologyManager(.05, Tolerance);
        var a = AddEndpoint(default);
        var b = AddEndpoint(Corner);
        if (distinctDefinitions)
            manager.AddDefinition(a, ReadBoundaryDefinition(Corner));
        var source = Source(first, second, new(.02, .98)) with
        {
            Start = a, End = b, StartDefinition = 0, EndDefinition = 0,
        };
        if (analytic)
            source = source with { Curve = new Line3d(default, new(1, 1, 0)) };
        var id = manager.AddEdge(source);
        var expected = (await ReadReference())[analytic ? "analytic-diagonal" : "diagonal"];

        var (left, right) = manager.ImprintFaceSections(first, second, [id], trackProvenance: true);
        await CheckSide(left, first.Vertices.Length, isSecond: false);
        await CheckSide(right, second.Vertices.Length, isSecond: true);
        var oneSide = manager.ImprintFaceSections(second, [id]);
        await CheckSide(oneSide, second.Vertices.Length, isSecond: true);
        await Assert.That(manager.GetEdge(id).Interval).IsEqualTo(new ParameterInterval(.02, .98));

        ProtoVertexId AddEndpoint(Point3d point)
        {
            var proto = manager.AddVertex(point, Tolerance);
            manager.AddDefinition(proto, ReadBoundaryDefinition(point));
            return proto;
        }

        ProtoVertexDefinition ReadBoundaryDefinition(Point3d point) =>
            new(point, Tolerance, EdgeContact(first, point), EdgeContact(second, point));

        async Task CheckSide(ProtoFaceSectionImprint imprint, int originalCount, bool isSecond)
        {
            var start = imprint.Vertices[new(a, 0, isSecond)];
            var end = imprint.Vertices[new(b, 0, isSecond)];
            await Assert.That(start.Index >= originalCount && end.Index >= originalCount).IsTrue();
            if (distinctDefinitions)
                await Assert.That(imprint.Vertices[new(a, 1, isSecond)]).IsEqualTo(end);
            var edgeId = imprint.Edges[(id, isSecond)];
            var edge = imprint.Body.GetEdge(edgeId);
            await Assert.That(edge.StartVertex).IsEqualTo(start);
            await Assert.That(edge.EndVertex).IsEqualTo(end);
            await CheckBody(imprint.Body, edgeId, expected);
            if (analytic)
            {
                var record = BrepConverter.ToRecordWithRadialUses(imprint.Body);
                var restored = BrepConverter.ToKernel(record).GetEdge(edgeId);
                await Assert.That(restored.CurveLabel is LineSegment3d).IsTrue();
                var label = (LineSegment3d)restored.CurveLabel!;
                await Assert.That(label.Start.OffsetFrom(default).Length).IsLessThan(1e-12);
                await Assert.That(label.End.OffsetFrom(Corner).Length).IsLessThan(1e-12);
                await CheckNative(restored.Curve, expected);
            }
        }
    }

    /// <summary>Matches the pinned closest final vertex on each operand while excluding disconnected topology.</summary>
    [Test]
    [Arguments("endpoint-face")]
    [Arguments("endpoint-tie")]
    [Arguments("endpoint-last")]
    [Arguments("endpoint-edge")]
    [Arguments("endpoint-missing")]
    public async Task Should_pick_the_nearest_incident_vertex_using_definition_order_for_ties(string name)
    {
        var (left, right) = Sheets();
        var orphan = new Point3d(.02, .02, 0);
        var first = WithUnrelatedTopology(left);
        var second = WithUnrelatedTopology(right);
        var manager = new ProtoTopologyManager(.05, Tolerance);
        var id = manager.AddVertex(default, Tolerance);
        manager.AddDefinition(id, new(default, Tolerance, VertexContact(first, Corner), VertexContact(second, default)));
        manager.AddDefinition(id, new(default, Tolerance, VertexContact(first, default), VertexContact(second, Corner)));
        manager.AddDefinition(id, new(default, Tolerance, VertexContact(first, orphan), VertexContact(second, orphan)));
        manager.AddDefinition(id, new(default, Tolerance, VertexContact(first, new(1, 0, 0))));
        var sourceFace = name == "endpoint-missing" ? new BrepFaceId(1) : Face;
        var sourceEdge = name == "endpoint-edge" ? first.ClassifyFaceUv(Face, new(1, .5)).Edge : null;
        var source = new ProtoBoundaryContact(first, new(default, 0, edge: sourceEdge, face: sourceFace));
        var other = new ProtoBoundaryContact(second, new(default, 0, face: Face));
        var interval = new ParameterInterval(name == "endpoint-tie" ? .5 : .02, .98);
        var diagonal = new BSplineCurve(1, [default, Corner], [0, 0, 1, 1]);
        var guide = new ProtoEdgeCurve(diagonal, interval);
        var atStart = name != "endpoint-last";
        var native = (await ReadReference())[name];

        var firstVertex = manager.SelectSectionVertex(id, guide, atStart, source, isSecond: false,
            manager.ImprintBoundaryAndFaceVertices(first, default));
        var secondVertex = manager.SelectSectionVertex(id, guide, atStart, other, isSecond: true,
            manager.ImprintBoundaryAndFaceVertices(second, default));

        await Check(firstVertex, first, 0);
        await Check(secondVertex, second, 4);

        Brep WithUnrelatedTopology(Brep body) => new([.. body.Vertices, new(orphan)], body.Edges.ToArray(),
            body.Loops.ToArray(), [.. body.Faces, body.GetFace(Face).WithLoops([])], body.Shells.ToArray(), body.Regions.ToArray());

        async Task Check(BrepVertexId? vertex, Brep body, int offset)
        {
            if (native[offset] == 0)
            {
                await Assert.That(vertex).IsNull();
                return;
            }
            await Assert.That(vertex.HasValue).IsTrue();
            var point = body.GetVertex(vertex!.Value).Point;
            await Assert.That(point.OffsetFrom(new(native[offset + 1], native[offset + 2], native[offset + 3])).Length)
                .IsLessThan(1e-12);
        }
    }

    /// <summary>Uses the selected endpoints from distinct definitions when inserting both copies of a section.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_extend_the_same_intersection_through_the_known_vertices_of_both_faces(bool distinctDefinitions)
    {
        var (first, second) = Sheets();
        var manager = new ProtoTopologyManager(.05, Tolerance);
        var a = manager.AddVertex(default, Tolerance);
        var b = AddKnownVertex(Corner);
        if (distinctDefinitions)
        {
            manager.AddDefinition(a, new(new(.5, .5, 0), Tolerance, VertexContact(first, Corner), VertexContact(second, default)));
            manager.AddDefinition(a, new(new(.5, .5, 0), Tolerance, VertexContact(first, default), VertexContact(second, Corner)));
        }
        else
            manager.AddDefinition(a, new(default, Tolerance, VertexContact(first, default), VertexContact(second, default)));
        var source = Source(first, second, new(.02, .98)) with
        {
            Start = a, End = b, StartDefinition = 0, EndDefinition = 0,
        };
        var sectionId = manager.AddEdge(source);
        var left = manager.ImprintFaceSections(first, [sectionId]);
        var right = manager.ImprintFaceSections(second, [sectionId]);
        var expected = (await ReadReference())["diagonal"];
        await CheckBody(left.Body, left.Edges[(sectionId, false)], expected);
        await CheckBody(right.Body, right.Edges[(sectionId, true)], expected);
        await Assert.That(manager.GetEdge(sectionId).Interval).IsEqualTo(source.Interval);
        await Assert.That(first.Faces.Length).IsEqualTo(1);
        await Assert.That(second.Faces.Length).IsEqualTo(1);
        await Assert.That(left.Body.GetEdge(left.Edges[(sectionId, false)]).StartVertex).IsEqualTo(VertexContact(first, default).Witness.Vertex);
        await Assert.That(right.Body.GetEdge(right.Edges[(sectionId, true)]).StartVertex).IsEqualTo(VertexContact(second, default).Witness.Vertex);

        ProtoVertexId AddKnownVertex(Point3d point)
        {
            var id = manager.AddVertex(point, Tolerance);
            manager.AddDefinition(id, new(point, Tolerance, VertexContact(first, point), VertexContact(second, point)));
            return id;
        }
    }

    /// <summary>Uses the first operand's point only when distinct selected vertices fit the raw tolerance.</summary>
    [Test]
    public async Task Should_use_the_first_body_vertex_of_the_selected_definition_within_the_raw_edge_tolerance()
    {
        var (first, _) = Sheets();
        var offset = 0.00001;
        var near = new Point3d(offset, 0, 0);
        var second = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(near, new(1, 0, 0), new(0, 0, 1)),
            new(0, 0, 1, 1));
        var manager = new ProtoTopologyManager(.05, Tolerance);
        var id = manager.AddVertex(default, 2 * offset);
        manager.AddDefinition(id, new(Corner, Tolerance, VertexContact(first, Corner), VertexContact(second, near)));
        manager.AddDefinition(id, new(near, Tolerance, VertexContact(first, default), VertexContact(second, near)));
        var sources = Source(first, second, new(.02, .98)).Definition!.Value.Sources!.Value;
        var close = new SectionVertexPair(VertexContact(first, default).Witness.Vertex, VertexContact(second, near).Witness.Vertex);
        var far = close with { First = VertexContact(first, Corner).Witness.Vertex };

        await Assert.That(manager.ResolveSectionFitTarget(id, close, sources, offset * .5)).IsNull();
        await Assert.That(manager.ResolveSectionFitTarget(id, close, sources, offset)).IsEqualTo((default(Point3d), 0d));
        await Assert.That(manager.ResolveSectionFitTarget(id, far, sources, offset)).IsNull();
    }

    [Test]
    [Arguments("pole-start", false)]
    [Arguments("pole-end", true)]
    public async Task Should_move_the_spatial_and_uv_end_controls_to_the_pole_without_changing_the_interval(string name, bool atEnd)
    {
        double[] sides = [0, 0, 1, 1];
        var first = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [default, default, new(1, -.4, 0), new(1, .6, 0)], sides, sides));
        await Assert.That(first.GetFace(Face).Surface.FindSingularities()).IsEqualTo(SurfaceBoundarySides.MinimumU);
        var second = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(-.25, 0, -.4), new(1, 0, 0), new(0, 0, 1)),
            new(0, 0, 1.5, 1));
        double[] knots = [0, 0, 0, 1, 1, 1];
        double[] controls = atEnd ? [.9, .5, .01] : [.01, .5, .9];
        double[] weights = atEnd ? [1.2, .8, 1] : [1, .8, 1.2];
        var spatial = MakeCurve(0, 0);
        var contacts = new ProtoEdgeSources(new(first, new(new(.5, 0, 0), 0, face: Face)),
            new(second, new(new(.5, 0, 0), 0, face: Face)));
        var source = new ProtoEdge(spatial, new(0, 1), null, null)
        {
            Definition = new(Tolerance, contacts, ToUv(MakeCurve(0, .4)), ToUv(MakeCurve(.25, .4))),
        };
        var before = ProtoTopologyManager.FitKnownSectionEnds(source, atEnd ? null : default(Point3d),
            atEnd ? default(Point3d) : null, default, .005, .005);
        // A regular continuation may reach the pole exactly. The control edit keeps the old interval.
        await Assert.That(ReferenceEquals(before.Curve, spatial) || before.Interval != source.Interval).IsTrue();

        var fitted = ProtoTopologyManager.FitKnownSectionEnds(source, atEnd ? null : default(Point3d),
            atEnd ? default(Point3d) : null, default, .012, .012);
        await Assert.That(fitted.Interval).IsEqualTo(source.Interval);
        await Assert.That(((BSplineCurve)fitted.Curve).Weights.ToArray()).IsEquivalentTo(weights);
        var reference = await ReadReference();
        await CheckNative(fitted.Curve, reference[name]);
        await CheckNative((ICurve3d)fitted.Definition!.Value.FirstTrim!, reference[name + "-first"]);
        await CheckNative((ICurve3d)fitted.Definition.Value.SecondTrim!, reference[name + "-second"]);

        BSplineCurve MakeCurve(double offset, double v) =>
            new(2, Array.ConvertAll(controls, u => new Point3d(u + offset, v, 0)), knots, weights);

        static HomogeneousBSplineCurve2d ToUv(BSplineCurve curve)
        {
            var basis = curve.ToHomogeneousCurve();
            var points = Array.ConvertAll(basis.ControlPoints.ToArray(),
                p => new HomogeneousPoint2d(new(p.Numerator.X, p.Numerator.Y), p.Weight));
            return new(basis.Degree, points, basis.Knots);
        }
    }

    [Test]
    public async Task Should_shorten_the_interval_and_clip_both_uv_trims_to_the_same_parameters()
    {
        var (first, second) = Sheets();
        var source = Source(first, second, new(-.02, 1.02));
        var fitted = ProtoTopologyManager.FitKnownSectionEnds(source, default(Point3d), Corner, default);
        await Assert.That(fitted.Interval.Min).IsEqualTo(0).Within(1e-12);
        await Assert.That(fitted.Interval.Max).IsEqualTo(1).Within(1e-12);
        await Assert.That(ReferenceEquals(fitted.Curve, source.Curve)).IsTrue();
        foreach (var uv in new[] { fitted.Definition!.Value.FirstTrim!, fitted.Definition.Value.SecondTrim! })
        {
            await Assert.That(uv.DomainStart).IsEqualTo(fitted.Interval.Min);
            await Assert.That(uv.DomainEnd).IsEqualTo(fitted.Interval.Max);
            await Assert.That(uv.Evaluate(uv.DomainEnd).DistanceTo(new(1, 1))).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_leave_the_section_unchanged_when_distance_or_the_second_lift_refuses_extension(bool badLift)
    {
        var (first, second) = Sheets();
        var source = Source(first, second, badLift ? new(0, .98) : new(0, .85), secondUvShift: badLift ? .01 : 0);
        var fitted = ProtoTopologyManager.FitKnownSectionEnds(source, null, Corner, default);
        await Assert.That(fitted.Interval).IsEqualTo(source.Interval);
        await Assert.That(ReferenceEquals(fitted.Curve, source.Curve)).IsTrue();
        await Assert.That(ReferenceEquals(fitted.Definition!.Value.FirstTrim, source.Definition!.Value.FirstTrim)).IsTrue();
        await Assert.That(ReferenceEquals(fitted.Definition!.Value.SecondTrim, source.Definition!.Value.SecondTrim)).IsTrue();
    }

    private static async Task CheckBody(Brep body, BrepEdgeId id, double[] expected)
    {
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.GetRadialEdgeUses(id).Length).IsEqualTo(2);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        var edge = body.GetEdge(id);
        await Assert.That(edge.Interval.Min).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(edge.Interval.Max).IsEqualTo(expected[1]).Within(1e-12);
        await CheckNative(edge.Curve, expected);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static async Task CheckNative(ICurve3d curve, double[] expected)
    {
        await Assert.That(curve.DomainStart).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(curve.DomainEnd).IsEqualTo(expected[1]).Within(1e-12);
        for (var i = 2; i < expected.Length; i += 7)
        {
            var t = Math.Clamp(expected[i], curve.DomainStart, curve.DomainEnd);
            var jet = curve.EvaluateJet(t, t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            await Assert.That(jet.Position.OffsetFrom(new(expected[i + 1], expected[i + 2], expected[i + 3])).Length)
                .IsLessThan(1e-11);
            await Assert.That(jet.FirstDerivative.Subtract(new(expected[i + 4], expected[i + 5], expected[i + 6])).Length)
                .IsLessThan(1e-10);
        }
    }

    private static (ConicSectionForm Conic, BSplineCurve Curve, double NewParameter) ReadConic(double[] row)
    {
        var degree = (int)row[0];
        var knotCount = (int)row[1];
        var offset = 18 + knotCount;
        var points = new Point3d[(row.Length - offset) / 4];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var index = offset + 4 * i;
            points[i] = new(row[index], row[index + 1], row[index + 2]);
            weights[i] = row[index + 3];
        }
        if (!Frame3d.TryReadOrthonormalAxes(new(row[8], row[9], row[10]), new(row[11], row[12], row[13]),
                new(row[14], row[15], row[16]), out var frame))
            throw new InvalidDataException("The pinned conic frame is invalid.");
        var angular = new ParameterInterval(row[4] * (Math.PI / 180), row[5] * (Math.PI / 180));
        return (new(frame, row[6], row[7], angular, row[3] != 0), new(degree, points, row.AsSpan(18, knotCount), weights), row[17]);
    }

    private static (Brep First, Brep Second) Sheets(Bounds2d? bounds = null)
    {
        var domain = bounds ?? new Bounds2d(0, 0, 1, 1);
        var root = Math.Sqrt(.5);
        return (BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), domain),
            BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(.5, .5, -root), new(.5, .5, root)), domain));
    }

    private static ProtoEdge Source(Brep first, Brep second, ParameterInterval range, double secondUvShift = 0)
    {
        double[] knots = [range.Min, range.Min, range.Max, range.Max];
        var model = new BSplineCurve(1, [new(range.Min, range.Min, 0), new(range.Max, range.Max, 0)], knots);
        var a = new BSplineCurve2d(1, [new(range.Min, range.Min), new(range.Max, range.Max)], knots);
        var b = new BSplineCurve2d(1, [new(range.Min, range.Min + secondUvShift), new(range.Max, range.Max + secondUvShift)], knots);
        var contacts = new ProtoEdgeSources(new(first, new(new(.5, .5, 0), 0, face: Face)),
            new(second, new(new(.5, .5, 0), 0, face: Face)));
        return new(model, range, null, null) { Definition = new(Tolerance, contacts, a, b) };
    }

    private static ProtoBoundaryContact VertexContact(Brep body, Point3d target)
    {
        var index = Array.FindIndex(body.Vertices.ToArray(), vertex => vertex.Point.OffsetFrom(target).Length <= 1e-12);
        return new(body, new(target, 0, vertex: new(index)));
    }

    private static ProtoBoundaryContact EdgeContact(Brep body, Point3d target)
    {
        var location = body.ClassifyFaceUv(Face, new(target.X, target.Y), Tolerance);
        var witness = body.ClosestPointOnEdge(location.Edge!.Value, target, 0)!.Value;
        return new(body, witness);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("imprint_end_continuation", "TEDTOOLKIT_IMPRINT_END_CONTINUATION_REFERENCE");
}
