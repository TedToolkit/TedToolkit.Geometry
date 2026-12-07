namespace TedToolkit.Geometry.Tests;

internal sealed class ResolveSelfLoopTests
{
    /// <summary>Ports the native line cases above and below the short-edge threshold and the vertex definition's tolerance.</summary>
    [Test]
    [Arguments("long-absorbed", 5e-5, 1e-4, ProtoLoopResolutionKind.Absorbed)]
    [Arguments("long-split", 5e-4, 1e-4, ProtoLoopResolutionKind.Split)]
    [Arguments("short-absorbed", 1e-6, 1e-4, ProtoLoopResolutionKind.Absorbed)]
    [Arguments("short-discarded", 1e-6, 1e-7, ProtoLoopResolutionKind.Discarded)]
    public async Task Should_require_a_whole_curve_certificate_for_absorption(string name, double length, double vertexTolerance,
        ProtoLoopResolutionKind expected)
    {
        var topology = new ProtoTopologyManager(.01);
        var vertex = AddVertex(topology, vertexTolerance);
        var id = AddLineLoop(topology, vertex, default, new(length, 0, 0));
        var result = topology.ResolveSelfLoop(id);

        await Assert.That(result.Kind).IsEqualTo(expected);
        await CompareToNative(name, topology, vertex, result);
        if (expected == ProtoLoopResolutionKind.Split)
        {
            await Assert.That(topology.GetEdge(id).StartDefinition).IsEqualTo(0);
            await Assert.That(topology.GetEdge(id).EndDefinition).IsEqualTo(1);
            await Assert.That(topology.GetDefinitions(vertex)[1].Position).IsEqualTo(new Point3d(length, 0, 0));
        }
        else
        {
            await Assert.That(topology.GetDefinitions(vertex).Length).IsEqualTo(1);
            await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(0);
        }
    }

    /// <summary>Checks both operands for a fixed vertex and retains a bulging intersection when the hull leaves the end reach.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_match_native_fixed_vertex_loop_resolution(bool bulges, bool swapped)
    {
        var topology = new ProtoTopologyManager(.01);
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var contact = new ProtoBoundaryContact(body, new(default, 0, vertex: new(0)));
        var vertex = topology.AddVertex(default, 1e-5);
        topology.AddDefinition(vertex, swapped ? new(default, 1e-5, Second: contact) : new(default, 1e-5, First: contact));
        var far = new Point3d(5e-5, 0, 0);
        ICurve3d curve = bulges ? new BSplineCurve(2, [default, new(.001, .001, 0), far], [0, 0, 0, 1, 1, 1])
            : new LineSegment3d(default, far);
        var edge = new ProtoEdge(curve, new(0, 1), vertex, vertex);
        var id = topology.AddEdge(edge);

        var report = topology.ResolveSelfLoop(id);

        await Assert.That(report.Kind).IsEqualTo(bulges ? ProtoLoopResolutionKind.Refused : ProtoLoopResolutionKind.Discarded);
        await Assert.That(topology.GetDefinitions(vertex).Length).IsEqualTo(1);
        await CompareToNative(bulges ? "fixed-bulge" : "fixed-line", topology, vertex, report);
        await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(bulges ? 2 : 0);
        if (bulges)
            await Assert.That(topology.GetEdge(id)).IsEqualTo(edge);
    }

    /// <summary>Ports the native accepted and refused moves of a vertex definition that already absorbed a self-loop.</summary>
    [Test]
    [Arguments("moved-absorption", .0002, .001, true)]
    [Arguments("new-overlap", .005, .001, false)]
    [Arguments("existing-overlap", .000101, .00005, true)]
    public async Task Should_keep_the_absorbed_curve_covered_after_a_split(string name, double shift, double length, bool accepted)
    {
        var topology = new ProtoTopologyManager(.01);
        var vertex = AddVertex(topology, 1e-4);
        var absorbed = AddLineLoop(topology, vertex, default, new(5e-5, 0, 0));
        var absorb = topology.ResolveSelfLoop(absorbed);
        await Assert.That(absorb.Kind).IsEqualTo(ProtoLoopResolutionKind.Absorbed);
        var next = AddLineLoop(topology, vertex, new(shift, 0, 0), new(shift, length, 0));
        var before = topology.GetEdge(next);

        var result = topology.ResolveSelfLoop(next);

        var definition = topology.GetDefinitions(vertex)[0];
        await Assert.That(result.Kind).IsEqualTo(accepted ? ProtoLoopResolutionKind.Split : ProtoLoopResolutionKind.Refused);
        await CompareToNative(name, topology, vertex, result);
        if (accepted)
        {
            await Assert.That(definition.Position).IsEqualTo(new Point3d(shift, 0, 0));
            await Assert.That(definition.Tolerance >= shift && definition.Tolerance < 2.0001e-4).IsTrue();
            await Assert.That(topology.GetEdge(next).EndDefinition).IsEqualTo(1);
        }
        else
        {
            await Assert.That(definition.Position).IsEqualTo(default(Point3d));
            await Assert.That(definition.Tolerance).IsEqualTo(1e-4);
            await Assert.That(topology.GetEdge(next)).IsEqualTo(before);
        }
    }

    /// <summary>Reuses captured definitions in physical order and tiles the interval of each reversed support.</summary>
    [Test]
    public async Task Should_split_at_captured_definitions_across_curve_charts()
    {
        var topology = new ProtoTopologyManager(.01);
        var vertex = AddVertex(topology, 1e-5);
        foreach (var point in new[] { new Point3d(2, 0, 0), new Point3d(1.5, 0, 0), new Point3d(.5, 0, 0),
            new Point3d(1, .01, 0), new Point3d(1e-6, 0, 0) })
            topology.AddDefinition(vertex, new(point, 1e-5));
        var line = new LineSegment3d(default, new(2, 0, 0));
        var reverse = new Line3d(new(12, 0, 0), new(-1, 0, 0));
        var id = topology.AddEdge(new ProtoEdge(line, new(0, 1), vertex, vertex)
        {
            OtherCurves = new[] { new ProtoEdgeCurve(reverse, new(10, 12), IsReversed: true) },
        });

        var result = topology.ResolveSelfLoop(id);

        await Assert.That(result.Kind).IsEqualTo(ProtoLoopResolutionKind.Split);
        var ids = result.Segments.ToArray();
        await Assert.That(ids.Length).IsEqualTo(3);
        await Assert.That(ids[0]).IsEqualTo(id);
        int[] definitions = [0, 3, 2, 1];
        double[] primary = [0, .25, .75, 1];
        double[] secondary = [12, 11.5, 10.5, 10];
        for (var i = 0; i < ids.Length; i++)
        {
            var piece = topology.GetEdge(ids[i]);
            await Assert.That(piece.Interval).IsEqualTo(new ParameterInterval(primary[i], primary[i + 1]));
            await Assert.That(piece.OtherCurves.Span[0].Interval).IsEqualTo(new ParameterInterval(secondary[i], secondary[i + 1]));
            await Assert.That(piece.OtherCurves.Span[0].IsReversed).IsTrue();
            await Assert.That(piece.StartDefinition).IsEqualTo(definitions[i]);
            await Assert.That(piece.EndDefinition).IsEqualTo(definitions[i + 1]);
        }
        await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(6);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(1);
    }

    /// <summary>Refuses the whole subdivision when a second curve cannot place the captured interior definition.</summary>
    [Test]
    public async Task Should_leave_the_edge_intact_when_a_secondary_split_fails()
    {
        var topology = new ProtoTopologyManager(.01);
        var vertex = AddVertex(topology, 1e-5);
        topology.AddDefinition(vertex, new(new(1, 0, 0), 1e-5));
        topology.AddDefinition(vertex, new(new(2, 0, 0), 1e-5));
        var line = new LineSegment3d(default, new(2, 0, 0));
        var offset = new LineSegment3d(new(0, .1, 0), new(2, .1, 0));
        var id = topology.AddEdge(new ProtoEdge(line, new(0, 1), vertex, vertex)
        {
            OtherCurves = new[] { new ProtoEdgeCurve(offset, new(0, 1)) },
        });
        var before = topology.GetEdge(id);

        var result = topology.ResolveSelfLoop(id);

        await Assert.That(result.Kind).IsEqualTo(ProtoLoopResolutionKind.Refused);
        await Assert.That(topology.GetEdge(id)).IsEqualTo(before);
        await Assert.That(topology.GetIncidentEdges(vertex).SequenceEqual([id, id])).IsTrue();
        await Assert.That(topology.GetDefinitions(vertex).Length).IsEqualTo(3);
    }

    /// <summary>Keeps a closed curve with real extent when neither a split nor absorption follows from its two ends.</summary>
    [Test]
    public async Task Should_retain_a_nondegenerate_closed_curve()
    {
        var topology = new ProtoTopologyManager(.01);
        var circle = new Circle3d(Frame3d.Identity, 1);
        var point = circle.Evaluate(0);
        var vertex = topology.AddVertex(point, 1e-5);
        topology.AddDefinition(vertex, new(point, 1e-5));
        var edge = new ProtoEdge(circle, new(0, Math.Tau), vertex, vertex);
        var id = topology.AddEdge(edge);

        await Assert.That(topology.ResolveSelfLoop(id).Kind).IsEqualTo(ProtoLoopResolutionKind.Retained);
        await Assert.That(topology.GetEdge(id)).IsEqualTo(edge);
        await Assert.That(topology.HasAbsorbedSelfLoop(vertex)).IsFalse();
    }

    /// <summary>Rebases both edge ends and the absorbed hull after the owning vertices are combined.</summary>
    [Test]
    public async Task Should_transfer_definition_indices_and_coverage_together()
    {
        var topology = new ProtoTopologyManager(.01);
        var survivor = topology.AddVertex(new(.04, 0, 0), 1e-5);
        topology.AddDefinition(survivor, new(new(.04, 0, 0), 1e-5));
        var removed = AddVertex(topology, 1e-4);
        var covered = AddLineLoop(topology, removed, default, new(5e-5, 0, 0));
        await Assert.That(topology.ResolveSelfLoop(covered).Kind).IsEqualTo(ProtoLoopResolutionKind.Absorbed);
        var split = AddLineLoop(topology, removed, new(.0002, 0, 0), new(.0002, .001, 0));
        await Assert.That(topology.ResolveSelfLoop(split).Kind).IsEqualTo(ProtoLoopResolutionKind.Split);

        topology.CombineVertices(survivor, removed);

        var joined = topology.GetEdge(split);
        await Assert.That(joined.Start).IsEqualTo(survivor);
        await Assert.That(joined.End).IsEqualTo(survivor);
        await Assert.That(joined.StartDefinition).IsEqualTo(1);
        await Assert.That(joined.EndDefinition).IsEqualTo(2);
        var next = AddLineLoop(topology, survivor, new(.005, 0, 0), new(.005, 0, .001));
        await Assert.That(topology.ResolveSelfLoop(next).Kind).IsEqualTo(ProtoLoopResolutionKind.Refused);
        await Assert.That(topology.GetDefinitions(survivor)[1].Position).IsEqualTo(new Point3d(.0002, 0, 0));
    }

    private static async Task CompareToNative(string name, ProtoTopologyManager topology, ProtoVertexId vertex, ProtoLoopResolution result)
    {
        var native = (await CurvatureSampleReference.Read())[$"proto-loop-{name}"];
        await Assert.That(result.Kind != ProtoLoopResolutionKind.Refused).IsEqualTo(native[0] == 1);
        await Assert.That(result.Kind is not (ProtoLoopResolutionKind.Absorbed or ProtoLoopResolutionKind.Discarded)).IsEqualTo(native[1] == 1);
        await Assert.That(topology.HasAbsorbedSelfLoop(vertex)).IsEqualTo(native[2] == 1);
        await Assert.That(topology.GetDefinitions(vertex).Length).IsEqualTo((int)native[3]);
        var first = topology.GetDefinitions(vertex)[0];
        await Assert.That(first.Position.X).IsEqualTo(native[4]).Within(1e-17);
        await Assert.That(first.Tolerance).IsEqualTo(native[5]).Within(1e-17);
    }

    private static ProtoVertexId AddVertex(ProtoTopologyManager topology, double tolerance)
    {
        var vertex = topology.AddVertex(default, tolerance);
        topology.AddDefinition(vertex, new(default, tolerance));
        return vertex;
    }

    private static ProtoEdgeId AddLineLoop(ProtoTopologyManager topology, ProtoVertexId vertex, Point3d start, Point3d end) =>
        topology.AddEdge(new(new LineSegment3d(start, end), new(0, 1), vertex, vertex));
}
