// Exercises the common contact and whole-definition coverage rules of SolidCore's proto edge resolution.

namespace TedToolkit.Geometry.Tests.ProtoTopologyManagerTests;

internal sealed class ImprintCollapsedSectionDefinitionsTests
{
    private const double Tolerance = 1e-5;
    private const double Drift = 2e-11;
    private static readonly Point3d Anchor = new(10, 20, 29);

    /// <summary>Records an omitted section when every independently timed definition fits the same contact on both sheets.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_omit_duplicate_roundoff_sections_with_one_materialized_contact(bool reversed)
    {
        var (graph, first, second, id, owner) = Fixture(reversed);
        var (left, right) = graph.ImprintFaceSections(first, second, [id], trackProvenance: true);
        await VerifySide(left, first, id, owner, false);
        await VerifySide(right, second, id, owner, true);
    }

    /// <summary>Requires complete tiny guides and lifts at one explicit topological contact.</summary>
    [Test]
    [Arguments("closed spatial run")]
    [Arguments("displaced authored lift")]
    [Arguments("distinct end definition")]
    [Arguments("nonincident edge witness")]
    public async Task Should_refuse_noncollapsed_or_differently_anchored_definitions(string changed)
    {
        var (graph, first, second, id, owner) = Fixture(reversed: false);
        var section = graph.GetEdge(id);
        var alternate = section.OtherCurves.Span[0];
        var definition = alternate.Definition!.Value;
        var sources = definition.Sources!.Value;
        if (changed == "closed spatial run")
        {
            var native = new ParameterInterval(8, 9);
            alternate = NewDefinition(first, sources, native, closed: true);
        }
        else if (changed == "displaced authored lift")
        {
            var far = new HomogeneousBSplineCurve2d(1,
                [new(new(0, 1e-6), 1), new(new(1, 1e-6), 1)], [8, 8, 9, 9]);
            var sample = far.Evaluate(alternate.Interval.Midpoint);
            var lifted = second.GetFace(new(0)).Surface.Evaluate(sample.X, sample.Y);
            await Assert.That(lifted.OffsetFrom(Anchor).Length).IsGreaterThan(Drift);
            alternate = alternate with { Definition = definition with { SecondTrim = far } };
        }
        else if (changed == "distinct end definition")
        {
            graph.AddDefinition(owner, graph.GetDefinitions(owner)[0]);
            section = section with { EndDefinition = 1 };
        }
        else
        {
            alternate = alternate with { Definition = definition with { Sources = sources with { Second = OnEdge(second, 1, 0) } } };
        }

        var disputed = graph.AddEdge(section with { OtherCurves = new[] { alternate } });
        await Assert.That(() => graph.ImprintFaceSections(first, second, [disputed])).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a roundoff-sized guide when its selected proto contact cannot cover the complete interval.</summary>
    [Test]
    [Arguments(1e-12)]
    [Arguments(0d)]
    public async Task Should_not_omit_a_run_outside_its_contact_tolerance(double contactTolerance)
    {
        var (graph, first, second, id, owner) = Fixture(reversed: false, contactTolerance: contactTolerance);
        await Assert.That(graph.GetVertex(owner).Tolerance).IsEqualTo(Tolerance);
        await Assert.That(graph.GetDefinitions(owner)[0].Tolerance).IsEqualTo(contactTolerance);
        await Assert.That(() => graph.ImprintFaceSections(first, second, [id])).Throws<NotSupportedException>();
    }

    /// <summary>Measures coverage from the selected proto contact even when both materialized vertices have the same position.</summary>
    [Test]
    public async Task Should_not_omit_a_run_that_fits_the_body_anchor_but_not_the_contact_center()
    {
        const double tolerance = 4.5e-11;
        var (graph, first, second, id, owner) = Fixture(reversed: false, contactTolerance: tolerance, contactOffset: -4e-11);
        var materializedAnchor = first.GetVertex(new(0)).Point;
        var center = graph.GetDefinitions(owner)[0].Position;
        await Assert.That(second.GetVertex(new(0)).Point).IsEqualTo(materializedAnchor);
        var section = graph.GetEdge(id);
        var end = section.Curve.Evaluate(section.Interval.Max, SplineKnotSide.Left);
        await Assert.That(end.OffsetFrom(materializedAnchor).Length).IsLessThan(tolerance);
        await Assert.That(end.OffsetFrom(center).Length).IsGreaterThan(tolerance);
        await Assert.That(() => graph.ImprintFaceSections(first, second, [id])).Throws<NotSupportedException>();
    }

    private static (ProtoTopologyManager Graph, Brep First, Brep Second, ProtoEdgeId Id, ProtoVertexId Owner) Fixture(bool reversed,
        double contactTolerance = Tolerance, double contactOffset = 0)
    {
        var plane = new PlanarSurface3d(Anchor, new(1, 0, 0), new(0, 1, 0));
        var first = BrepPrimitives.CreatePlanarRectangle(plane, new Bounds2d(0, 0, 2, 2));
        var second = BrepPrimitives.CreatePlanarRectangle(plane, new Bounds2d(0, 0, 2, 2));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var owner = graph.AddVertex(Anchor, Tolerance);
        graph.AddDefinition(owner, new(new(Anchor.X + contactOffset, Anchor.Y, Anchor.Z), contactTolerance, AtVertex(first), AtVertex(second)));
        var primary = NewDefinition(first, new(OnEdge(first, 0, 0), OnEdge(second, 0, 0)), new(4, 5));
        var alternate = NewDefinition(first, new(OnEdge(first, 0, 0), OnEdge(second, 3, 1)), new(8, 9), reversed);
        var id = graph.AddEdge(new(primary.Curve, primary.Interval, owner, owner)
        {
            Tolerance = Tolerance,
            Definition = primary.Definition,
            OtherCurves = new[] { alternate },
            StartDefinition = 0,
            EndDefinition = 0,
        });
        return (graph, first, second, id, owner);
    }

    private static ProtoEdgeCurve NewDefinition(Brep body, ProtoEdgeSources sources, ParameterInterval native, bool reversed = false,
        bool closed = false)
    {
        Point2d[] controls = closed
            ? [default, new(1e-6, 0), new(1e-6, 1e-6), new(0, 1e-6), default]
            : reversed ? [new(1, 0), default] : [default, new(1, 0)];
        double[] knots = closed
            ? [native.Min, native.Min, native.Evaluate(.25), native.Midpoint, native.Evaluate(.75), native.Max, native.Max]
            : [native.Min, native.Min, native.Max, native.Max];
        var spatial = new BSplineCurve(1, [.. controls.Select(point => new Point3d(point.X, point.Y, 0))], knots);
        var trim = new HomogeneousBSplineCurve2d(1,
            [.. controls.Select(point => new HomogeneousPoint2d(new(point.X, point.Y), 1))], knots);
        var active = closed ? native : reversed ? new(native.Max - Drift, native.Max) : new(native.Min, native.Min + Drift);
        return new(new CurveOnSurface(body.GetFace(new(0)).Surface, spatial), active, reversed)
        {
            Definition = new(Tolerance, sources, trim, trim),
        };
    }

    private static ProtoBoundaryContact AtVertex(Brep body) => new(body, new(Anchor, 0, vertex: new(0)));

    private static ProtoBoundaryContact OnEdge(Brep body, int index, double station)
    {
        var edge = new BrepEdgeId(index);
        var point = body.GetEdge(edge).Curve.Evaluate(station);
        return new(body, new(point, 0, edge: edge, edgeParameter: station, face: new(0)));
    }

    private static async Task VerifySide(ProtoFaceSectionImprint result, Brep source, ProtoEdgeId id, ProtoVertexId owner, bool other)
    {
        await Assert.That(result.Edges.Count).IsEqualTo(0);
        await Assert.That(result.OmittedSections!.Single().Key).IsEqualTo((id, other));
        var vertex = result.Vertices[new(owner, 0, other)];
        await Assert.That(result.OmittedSections![(id, other)].Vertex).IsEqualTo(vertex);
        await Assert.That(result.Body.GetVertex(vertex)).IsEqualTo(source.GetVertex(new(0)));
        await Assert.That(result.Edits!.Faces).IsEmpty();
        await Assert.That(result.Edits.Edges).IsEmpty();
        await Assert.That(result.Body.Edges.SequenceEqual(source.Edges)).IsTrue();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }
}
