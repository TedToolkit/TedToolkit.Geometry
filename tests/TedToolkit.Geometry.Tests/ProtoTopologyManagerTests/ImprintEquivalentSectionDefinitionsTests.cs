// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// The convex cut fixture follows solidcore-ops/src/blend.rs::cut_running_out.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintEquivalentSectionDefinitionsTests
{
    private static readonly double GuideLength = Math.Sqrt(375);

    /// <summary>Reuses the source and extracted cut rims for reciprocal definitions with independent parameters.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_same_existing_edges_for_both_section_definitions(bool reversed)
    {
        var (intersections, original) = CreateChamferSections();
        var graph = intersections.Topology;
        var section = graph.GetEdge(original);
        var sibling = section.OtherCurves.ToArray().Single();
        var primary = section.PrimaryCurve.Definition!.Value.Sources!.Value;
        var alternate = sibling.Definition!.Value;
        var secondary = alternate.Sources!.Value;
        await Assert.That(section.PrimaryCurve.Interval != sibling.Interval).IsTrue();
        await Assert.That(primary.First.Witness.Edge).IsEqualTo(new BrepEdgeId(6));
        await Assert.That(primary.Second.IsOnFace).IsTrue();
        await Assert.That(secondary.First.IsOnFace).IsTrue();
        await Assert.That(secondary.Second.Witness.Edge).IsEqualTo(new BrepEdgeId(0));

        var id = original;
        if (reversed)
        {
            var curve = (BSplineCurve)sibling.Curve;
            var sum = curve.DomainStart + curve.DomainEnd;
            sibling = sibling with
            {
                Curve = curve.Reverse(),
                Interval = new(sum - sibling.Interval.Max, sum - sibling.Interval.Min),
                IsReversed = true,
                Definition = alternate with { FirstTrim = Reverse(alternate.FirstTrim!), SecondTrim = Reverse(alternate.SecondTrim!) },
            };
            id = graph.AddEdge(section with { OtherCurves = new[] { sibling } });
        }
        var (left, right) = graph.ImprintFaceSections(intersections.First, intersections.Second, [id], trackProvenance: true);
        await CheckExistingSide(left, id, false, explicitFace: 3, alternateFace: 5, from: 10, to: 11);
        await CheckExistingSide(right, id, true, explicitFace: 0, alternateFace: 1, from: 6, to: 7);
        await Assert.That(left.Body.Faces.Length).IsEqualTo(intersections.First.Faces.Length);
        await Assert.That(right.Body.Faces.Length).IsEqualTo(intersections.Second.Faces.Length);
    }

    /// <summary>Refuses a different run or a face witness that cannot certify the shared edge.</summary>
    [Test]
    [Arguments("different-run")]
    [Arguments("nonincident-face")]
    [Arguments("changed-lift")]
    public async Task Should_keep_refusing_bindings_that_do_not_prove_the_same_existing_edge(string changed)
    {
        var (intersections, original) = CreateChamferSections();
        var graph = intersections.Topology;
        var edge = graph.GetEdge(original);
        var sibling = edge.OtherCurves.ToArray().Single();
        var definition = sibling.Definition!.Value;
        var sources = definition.Sources!.Value;
        switch (changed)
        {
            case "different-run":
                var range = sibling.Interval;
                var from = sibling.Curve.Evaluate(range.Min);
                var to = sibling.Curve.Evaluate(range.Max);
                var middle = sibling.Curve.Evaluate(range.Midpoint).Along(new(0, 0, 1), .01);
                sibling = sibling with
                {
                    Curve = new BSplineCurve(2, [from, middle, to], [range.Min, range.Min, range.Min, range.Max, range.Max, range.Max]),
                };
                break;
            case "nonincident-face":
                var available = intersections.First;
                var face = new BrepFaceId(Enumerable.Range(0, available.Faces.Length)
                    .First(index => !available.GetFaceEdgeIds(new(index)).Contains(new BrepEdgeId(6))));
                var source = sources.First;
                var witness = source.Witness;
                sibling = sibling with
                {
                    Definition = definition with
                    {
                        Sources = sources with
                        {
                            First = source with
                            {
                                Witness = new(witness.Point, witness.Distance, face: face, surfaceParameters: witness.SurfaceParameters),
                            },
                        },
                    },
                };
                break;
            case "changed-lift":
                var uv = (BSplineCurve2d)definition.FirstTrim!;
                var displaced = new BSplineCurve2d(uv.Degree,
                    [.. uv.ControlPoints.ToArray().Select(point => new Point2d(point.X + .01, point.Y))], uv.Knots);
                sibling = sibling with { Definition = definition with { FirstTrim = displaced } };
                break;
        }

        var id = graph.AddEdge(edge with { OtherCurves = new[] { sibling } });
        await Assert.That(() => graph.ImprintFaceSections(intersections.First, intersections.Second, [id]))
            .Throws<NotSupportedException>();
    }

    private static async Task CheckExistingSide(ProtoFaceSectionImprint result, ProtoEdgeId id, bool isSecond,
        int explicitFace, int alternateFace, int from, int to)
    {
        var edge = result.Edges[(id, isSecond)];
        var actual = result.Body.GetEdge(edge);
        var owners = result.Body.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face.Index).ToArray();
        await Assert.That(new[] { actual.StartVertex!.Value.Index, actual.EndVertex!.Value.Index }).IsEquivalentTo(new[] { from, to });
        await Assert.That(owners).IsEquivalentTo(new[] { explicitFace, alternateFace });
        await Assert.That(result.Edits!.Faces).IsEmpty();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }

    private static BSplineCurve2d Reverse(ICurve2d source)
    {
        var spline = (BSplineCurve2d)source;
        var sum = spline.DomainStart + spline.DomainEnd;
        var controls = spline.ControlPoints.ToArray().Reverse().ToArray();
        var knots = spline.Knots.ToArray().Reverse().Select(knot => sum - knot).ToArray();
        return new(spline.Degree, controls, knots);
    }

    private static (ProtoBodyFaceIntersections Intersections, ProtoEdgeId Alias) CreateChamferSections()
    {
        const double halfWidth = 5, radius = 20, height = 10, setback = 2;
        var angle = Math.Asin(halfWidth / radius);
        var source = BrepPrimitives.CreateLinearSweep([
            Line(new(0, -halfWidth, 0), new(GuideLength, -halfWidth, 0)),
            new CircularArc3d(new Circle3d(Frame3d.Identity, radius), -angle, angle).ToBSplineCurve(),
            Line(new(GuideLength, halfWidth, 0), new(0, halfWidth, 0)),
            Line(new(0, halfWidth, 0), new(0, -halfWidth, 0)),
        ], new(0, 0, 1), height);
        if (!Frame3d.TryCreate(new(0, -halfWidth, height), new(0, 0, -1), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The chamfer test frame is invalid.");
        var past = source.GetBounds().Size.Length + GuideLength + setback;
        Point2d a = new(setback, 0), b = new(0, setback);
        var loop = new PlanarProfileLoop([new ProfileLine(default, a), new ProfileLine(a, b), new ProfileLine(b, default)]);
        var prism = BrepPrimitives.CreateProfilePrism(new(loop, []), frame, -past, GuideLength + past);
        var overlap = Brep.Boolean(source, prism, BrepBooleanOperation.Intersection);
        var record = BrepConverter.ToRecord(overlap);
        var piece = BrepConverter.ToKernel(record.ExtractMaterialRegions([record.GetMaterialRegionIndices().Single()]).Record,
            validateTopology: true);
        (source, piece) = Brep.MatchBooleanOperandTolerances(source, piece);
        var zone = Math.Max(source.Tolerance, piece.Tolerance);
        var intersections = ProtoTopologyManager.IntersectBodyFaces(source, piece, zone, applyBooleanStripRules: true);
        var alias = intersections.Edges.Single(id => !intersections.Topology.GetEdge(id).OtherCurves.IsEmpty);
        return (intersections, alias);
    }

    private static BSplineCurve Line(Point3d from, Point3d to) => new LineSegment3d(from, to).ToBSplineCurve();
}
