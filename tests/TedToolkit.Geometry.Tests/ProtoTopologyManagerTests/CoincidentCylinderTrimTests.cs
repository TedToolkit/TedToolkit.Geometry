// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentCylinderTrimTests
{
    private const double Tolerance = 5e-6;

    [Test]
    [Arguments("coincident-cylinder-partial", false)]
    [Arguments("coincident-cylinder-partial", true)]
    [Arguments("coincident-cylinder-seam", false)]
    [Arguments("coincident-cylinder-seam", true)]
    public async Task Should_discover_the_same_spatial_boundary_in_different_cylinder_charts(string key, bool swap)
    {
        var seam = key == "coincident-cylinder-seam";
        var formA = Cylinder(seam ? new(0, -1, Math.Tau, 2) : new(.15, -1, 1.8, 2));
        var formB = Cylinder(seam ? new(-.35, .25, .42, 3) : new(-.2, .25, 1.2, 3));
        var a = BrepPrimitives.CreateSurfaceSheet(formA);
        var b = BrepPrimitives.CreateSurfaceSheet(formB.Spline.Extract(formB.ModeledDomain).ReverseU().SwapUV()
            .Reparameterize(new(3, -4, 7, 101)));
        var first = swap ? b : a;
        var second = swap ? a : b;
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var hit = topology.IntersectFacePair((first, new(0)), (second, new(0)), Tolerance);
        await Assert.That(hit.CoincidentFace.HasValue).IsTrue();
        var native = (await Native())[key];
        var expected = ReadCoverage(ReadNativeEdges(native));
        var actual = ReadCoverage(hit.Edges.ToArray().Select(id =>
        {
            var edge = topology.GetEdge(id);
            return (edge.Curve.Evaluate(edge.Interval.Min), edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
        }));
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
        {
            await Assert.That(actual[i].Ring).IsEqualTo(expected[i].Ring);
            await Assert.That(actual[i].Station).IsEqualTo(expected[i].Station).Within(2e-7);
            await Assert.That(actual[i].Range.Min).IsEqualTo(expected[i].Range.Min).Within(2e-7);
            await Assert.That(actual[i].Range.Max).IsEqualTo(expected[i].Range.Max).Within(2e-7);
        }
        foreach (var id in hit.Edges.ToArray())
            await CheckLifts(first.GetFace(new(0)).Surface, second.GetFace(new(0)).Surface, topology.GetEdge(id));
    }

    [Test]
    public async Task Should_keep_two_chart_representatives_when_a_trim_crosses_the_periodic_seam()
    {
        var first = Cylinder(new(-.4, 0, .65, 3));
        var second = Cylinder(new(0, 0, Math.Tau, 3));
        var hit = SurfaceIntersections.IntersectSplineSupports(first.Spline, first.ModeledDomain,
            second.Spline, second.ModeledDomain, Tolerance, useTrimBoundaries: true);
        var maps = hit.TrimCharts!.Value;
        var a = first.ToSplineParameters(new(-.3, .25));
        var b = first.ToSplineParameters(new(.58, 2.2));
        var uv = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [10, 10, 17, 17]);
        var pieces = maps.FirstToSecond(uv, default);
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].Source.DomainStart).IsEqualTo(10);
        await Assert.That(pieces[1].Source.DomainEnd).IsEqualTo(17);
        var cut = pieces[0].Source.DomainEnd;
        await Assert.That(pieces[1].Source.DomainStart).IsEqualTo(cut);
        await Assert.That(pieces[0].Target.Evaluate(cut).X).IsEqualTo(second.ModeledDomain.Max.X).Within(1e-10);
        await Assert.That(pieces[1].Target.Evaluate(cut).X).IsEqualTo(second.ModeledDomain.Min.X).Within(1e-10);
        foreach (var (source, target) in pieces)
            for (var i = 0; i <= 32; i++)
            {
                var t = double.Lerp(source.DomainStart, source.DomainEnd, i / 32d);
                var leftUv = source.Evaluate(t);
                var rightUv = target.Evaluate(t);
                await Assert.That(first.ModeledDomain.Contains(new(leftUv.X, leftUv.Y), 1e-11)).IsTrue();
                await Assert.That(second.ModeledDomain.Contains(new(rightUv.X, rightUv.Y), 1e-11)).IsTrue();
                var left = first.Spline.ActiveSurfaceBounds.Clamp(new Point2d(leftUv.X, leftUv.Y));
                var right = second.Spline.ActiveSurfaceBounds.Clamp(new Point2d(rightUv.X, rightUv.Y));
                var p = first.Spline.Evaluate(left.X, left.Y);
                await Assert.That(second.Spline.Evaluate(right.X, right.Y).OffsetFrom(p).Length).IsLessThan(2e-10);
            }
        await Assert.That(() => maps.FirstToSecond(uv, new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_transfer_the_native_ring_boundaries_in_the_archived_join()
    {
        var first = await LoadArchived("body");
        var second = await LoadArchived("kept");
        var a = first.GetFace(new(4));
        var b = second.GetFace(new(0));
        var frame = ((CylinderFaceLabel)a.SurfaceLabel!).Frame;
        var expected = ReadCoverage(ReadNativeEdges((await Native())["archived-cylinder-pair"])
            .Select(edge => (Local(edge.Start), Local(edge.End))));
        await Assert.That(expected.Length).IsEqualTo(2);
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var hit = topology.IntersectFacePair((first, new(4)), (second, new(0)), Tolerance);
        await Assert.That(hit.CoincidentFace.HasValue).IsTrue();
        var edges = hit.Edges.ToArray().Select(topology.GetEdge).ToArray();
        var actual = ReadCoverage(edges.Select(edge => (Local(edge.Curve.Evaluate(edge.Interval.Min)),
            Local(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)))));
        foreach (var native in expected)
            await Assert.That(actual.Any(piece => piece.Ring && native.Ring && Math.Abs(piece.Station - native.Station) < 1e-7 &&
                piece.Range.Contains(native.Range.Min, 1e-7) && piece.Range.Contains(native.Range.Max, 1e-7))).IsTrue();
        foreach (var edge in edges)
            await CheckLifts(a.Surface, b.Surface, edge);

        Point3d Local(Point3d point)
        {
            var offset = point.OffsetFrom(frame.Origin);
            return new(offset.Dot(frame.XAxis), offset.Dot(frame.YAxis), offset.Dot(frame.ZAxis));
        }

    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_resolve_the_tangent_pair_at_the_archived_blend_rail(bool swap)
    {
        var cylinder = (await LoadArchived("body"), new BrepFaceId(4));
        var blend = (await LoadArchived("kept"), new BrepFaceId(3));
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var hit = topology.IntersectFacePair(swap ? blend : cylinder, swap ? cylinder : blend, Tolerance);
        await Assert.That(hit.CoincidentFace.HasValue).IsFalse();
        await Assert.That(hit.IsolatedVertices.Length).IsEqualTo(1);
        var observed = topology.GetVertex(hit.IsolatedVertices.Span[0]).Position;
        var rail = (await Native())["archived-blend-rail"];
        await Assert.That(observed.OffsetFrom(new Point3d(rail[0], rail[1], rail[2])).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_imprint_the_archived_rings_and_plate_sections()
    {
        var first = await LoadArchived("body");
        var second = await LoadArchived("kept");
        var intersections = ProtoTopologyManager.IntersectBodyFaces(first, second, Tolerance, applyBooleanStripRules: true);
        await Assert.That(intersections.Edges.IsEmpty).IsFalse();
        await Assert.That(intersections.CoincidentFaces.Any(id =>
            intersections.Topology.GetCoincidentFace(id, first: true) == (first, new BrepFaceId(4)) &&
            intersections.Topology.GetCoincidentFace(id, first: false) == (second, new BrepFaceId(0)))).IsTrue();

        var graph = intersections.Topology;
        var sections = intersections.Edges.Where(id =>
            graph.GetEdge(id).Definition?.Sources is { } sources &&
            (sources.First.Witness.Edge == new BrepEdgeId(1) || sources.First.Witness.Face == new BrepFaceId(0)) &&
            sources.Second.Witness.Edge == new BrepEdgeId(0)).ToArray();
        await Assert.That(sections.Any(id => graph.GetEdge(id).IsSplitPart)).IsTrue();
        var left = graph.ImprintFaceSections(first, sections);
        var right = graph.ImprintFaceSections(second, sections);
        await Assert.That(left.Edges.Count).IsEqualTo(sections.Length);
        await Assert.That(right.Edges.Count).IsEqualTo(sections.Length);

        var reference = await Native();
        var frame = ((CylinderFaceLabel)first.GetFace(new(4)).SurfaceLabel!).Frame;
        var expected = ReadCoverage(ReadNativeEdges(reference["archived-cylinder-pair"])
            .Select(edge => (frame.ToLocal(edge.Start), frame.ToLocal(edge.End))));
        foreach (var imprint in new[] { left, right })
        {
            var ranges = imprint.Edges.Values.Distinct().Select(imprint.Body.GetEdge)
                .Select(edge => (frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min)),
                    frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left))));
            var coverage = ReadCoverage(ranges);
            await Assert.That(coverage.Length).IsEqualTo(1);
            var ring = coverage[0];
            var target = expected.Single(native => native.Ring && Math.Abs(ring.Station - native.Station) < 1e-7);
            await Assert.That(ring.Ring).IsTrue();
            await Assert.That(ring.Range.Min).IsEqualTo(target.Range.Min).Within(1e-7);
            await Assert.That(ring.Range.Max).IsEqualTo(target.Range.Max).Within(1e-7);
        }

        var lower = intersections.Edges.Where(id =>
        {
            var edge = graph.GetEdge(id);
            return edge.Definition?.Sources is { } sources &&
                sources.First.Witness.Edge == new BrepEdgeId(16) && sources.Second.Witness.Edge == new BrepEdgeId(2) &&
                Endpoint(left, edge, start: true, second: false) != Endpoint(left, edge, start: false, second: false) &&
                Endpoint(right, edge, start: true, second: true) == Endpoint(right, edge, start: false, second: true);
        }).ToArray();
        await Assert.That(lower.Length).IsGreaterThan(0);
        var leftPiece = graph.ImprintFaceSections(first, lower);
        var rightPoint = graph.ImprintFaceSections(second, lower);
        await Assert.That(leftPiece.Edges.Count).IsEqualTo(lower.Length);
        await Assert.That(rightPoint.Edges.Count).IsEqualTo(0);
        foreach (var id in lower)
        {
            var edge = graph.GetEdge(id);
            var vertex = rightPoint.Body.GetVertex(Endpoint(rightPoint, edge, start: true, second: true));
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                await Assert.That(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction)).OffsetFrom(vertex.Point).Length)
                    .IsLessThanOrEqualTo(vertex.Tolerance);
        }
        await CheckPlateBoundary(intersections, reference["archived-plate-boundary"]);

        static BrepVertexId Endpoint(ProtoFaceSectionImprint imprint, ProtoEdge edge, bool start, bool second) =>
            imprint.Vertices[start
                ? new(edge.Start!.Value, edge.StartDefinition!.Value, second)
                : new(edge.End!.Value, edge.EndDefinition!.Value, second)];
    }

    private static async Task CheckPlateBoundary(ProtoBodyFaceIntersections intersections, double[] native)
    {
        var graph = intersections.Topology;
        var bottom = intersections.Second.GetEdge(new(6));
        var center = bottom.Curve.Evaluate(bottom.Interval.Midpoint);
        var line = ReadNativeEdges(native).Single(edge => Math.Abs(edge.Start.Z - center.Z) < 1e-10 &&
            Math.Abs(edge.End.Z - center.Z) < 1e-10);
        var sections = intersections.Edges.Where(id =>
            graph.GetEdge(id).Definition?.Sources is { } sources &&
            sources.First.Witness.Face == new BrepFaceId(9) && sources.Second.Witness.Edge == new BrepEdgeId(6)).ToArray();
        await Assert.That(sections.Length).IsGreaterThan(1);
        await Assert.That(sections.Any(id => graph.GetEdge(id).IsSplitPart)).IsTrue();
        foreach (var body in new[] { intersections.First, intersections.Second })
        {
            var imprint = graph.ImprintFaceSections(body, sections);
            await Assert.That(imprint.Edges.Count).IsEqualTo(sections.Length);
            var ranges = new List<ParameterInterval>();
            foreach (var id in imprint.Edges.Values.Distinct())
            {
                var edge = imprint.Body.GetEdge(id);
                var from = edge.Curve.Evaluate(edge.Interval.Min);
                var to = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                await Assert.That(from.Y).IsEqualTo(line.Start.Y).Within(1e-8);
                await Assert.That(from.Z).IsEqualTo(line.Start.Z).Within(1e-8);
                await Assert.That(to.Y).IsEqualTo(line.End.Y).Within(1e-8);
                await Assert.That(to.Z).IsEqualTo(line.End.Z).Within(1e-8);
                ranges.Add(new(from.X, to.X));
            }
            var ordered = ranges.OrderBy(range => range.Min).ToArray();
            for (var i = 1; i < ordered.Length; i++)
                await Assert.That(ordered[i].Min).IsEqualTo(ordered[i - 1].Max).Within(1e-8);
            await Assert.That(ordered[0].Min).IsEqualTo(Math.Min(line.Start.X, line.End.X)).Within(1e-8);
            await Assert.That(ordered[^1].Max).IsEqualTo(Math.Max(line.Start.X, line.End.X)).Within(1e-8);
        }
    }

    /// <summary>Preserves the archived solid and both cap runs after eliminating their redundant divisions.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_the_original_curved_strip_as_one_manifold_solid(bool swap)
    {
        var first = await LoadArchived("body");
        var second = await LoadArchived("kept");
        var result = swap ? Brep.Boolean(second, first, BrepBooleanOperation.Union)
            : Brep.Boolean(first, second, BrepBooleanOperation.Union);

        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Geometry).IsValid).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo(16);
        await Assert.That(result.Edges.Length).IsEqualTo(58);
        await Assert.That(result.Vertices.Length).IsEqualTo(44);
        await CheckUnsplitCapRun(new(32.214051407527094, -10.5, 0), new(27.251372709610497, -15.055109945548432, 0),
            new(27.25199640566326, -15.04719764313167, 0));
        await CheckUnsplitCapRun(new(27.24842113450118, -15.091783848872309, -24), new(32.23172922992921, -10.5, -24),
            new(27.251797986352237, -15.049724595762823, -24));
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.GeometryChecked).IsTrue();
        await Assert.That(full.IsValid).IsTrue();
        await Assert.That(full.Findings.Any(finding => finding.Severity == BrepValidationSeverity.Unmeasured)).IsFalse();
        await Assert.That(result.Regions.ToArray().Count(region => !region.IsExterior)).IsEqualTo(1);
        await Assert.That(result.Regions.ToArray().Count(region => !region.IsVoid)).IsEqualTo(1);
        const double previousArea = 12255.270206685855;
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(previousArea).Within(1e-9 * previousArea);
        // SolidCore's curved_strip_join_union_is_one_valid_solid requires a residual within three enclosure widths.
        await Assert.That(result.GetVolume()).IsEqualTo(first.GetVolume() + second.GetVolume()).Within(3 * .04);
        if (!swap)
            await ArchivedStripVolumeEnclosureTests.Check(first, second, result);
        var vertexPoints = result.Vertices.ToArray().Select(v => v.Point).ToArray();
        var firstEnd = new Point3d(27.24842113450118, -15.09178384887231, -24);
        var secondEnd = new Point3d(27.248424211760682, -15.09174628248158, -24);
        var firstId = Array.FindIndex(vertexPoints, p => p.OffsetFrom(firstEnd).Length < 1e-11);
        var secondId = Array.FindIndex(vertexPoints, p => p.OffsetFrom(secondEnd).Length < 1e-11);
        await Assert.That(firstId >= 0 && secondId >= 0 && firstId != secondId &&
            result.Edges.ToArray().Any(e => (e.StartVertex?.Index, e.EndVertex?.Index) == (firstId, secondId) ||
                (e.StartVertex?.Index, e.EndVertex?.Index) == (secondId, firstId))).IsTrue();
        // Both original short blend runs now bound the large cap. The adjacent
        // three-edge cap closes directly from the survivor to the long blend run.
        var shortCaps = new List<BrepFaceId>();
        foreach (var pair in new[] {
            (new Point3d(32.23172922992921, -10.5, 0), new Point3d(32.214051407527094, -10.5, 0)),
            (new Point3d(27.251372709610497, -15.055109945548432, 0), new Point3d(27.248703167528202, -15.088335025741305, 0))
        })
        {
            var edge = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            {
                var e = result.GetEdge(id);
                var a = e.Curve.Evaluate(e.Interval.Min);
                var b = e.Curve.Evaluate(e.Interval.Max);
                return (a.OffsetFrom(pair.Item1).Length < 1e-9 && b.OffsetFrom(pair.Item2).Length < 1e-9) ||
                    (a.OffsetFrom(pair.Item2).Length < 1e-9 && b.OffsetFrom(pair.Item1).Length < 1e-9);
            });
            var support = result.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face).ToArray();
            await Assert.That(support.Count(id => result.GetFace(id).ProceduralBlend is not null)).IsEqualTo(1);
            shortCaps.Add(support.Single(id => result.GetFace(id).Plane is not null));
        }
        await Assert.That(shortCaps[0]).IsEqualTo(shortCaps[1]);
        await Assert.That(result.GetLoop(result.GetFace(shortCaps[0]).Loops[0]).TrimCount > 5).IsTrue();

        async Task CheckUnsplitCapRun(Point3d start, Point3d end, Point3d previousJoin)
        {
            const double resolution = 1e-7;
            var matches = Enumerable.Range(0, result.Edges.Length).Select(index => new BrepEdgeId(index)).Where(id =>
            {
                var edge = result.GetEdge(id);
                var a = edge.Curve.Evaluate(edge.Interval.Min);
                var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                return a.OffsetFrom(start).Length <= resolution && b.OffsetFrom(end).Length <= resolution ||
                    b.OffsetFrom(start).Length <= resolution && a.OffsetFrom(end).Length <= resolution;
            }).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            var foot = result.ClosestPointOnEdge(matches[0], previousJoin, 0);
            await Assert.That(foot.HasValue).IsTrue();
            await Assert.That(foot!.Value.Distance).IsLessThanOrEqualTo(resolution);
        }
    }

    private static SurfaceSplineForm Cylinder(Bounds2d bounds) =>
        SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(Frame3d.Identity, 2), bounds);

    private static async Task CheckLifts(BSplineSurface first, BSplineSurface second, ProtoEdge edge)
    {
        var definition = edge.Definition.GetValueOrDefault();
        for (var i = 0; i <= 8; i++)
        {
            var t = edge.Interval.Evaluate(i / 8d);
            var point = edge.Curve.Evaluate(t);
            var uv = first.ActiveSurfaceBounds.Clamp(definition.FirstTrim!.Evaluate(t));
            var st = second.ActiveSurfaceBounds.Clamp(definition.SecondTrim!.Evaluate(t));
            await Assert.That(first.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-8);
            await Assert.That(second.Evaluate(st.X, st.Y).OffsetFrom(point).Length).IsLessThan(1e-8);
        }
    }

    private static IEnumerable<(Point3d Start, Point3d End)> ReadNativeEdges(double[] row)
    {
        for (var i = 0; i < (int)row[0]; i++)
        {
            var at = 2 + i * 15;
            yield return (new(row[at], row[at + 1], row[at + 2]), new(row[at + 12], row[at + 13], row[at + 14]));
        }
    }

    private static (bool Ring, double Station, ParameterInterval Range)[] ReadCoverage(
        IEnumerable<(Point3d Start, Point3d End)> edges)
    {
        var result = new List<(bool Ring, double Station, ParameterInterval Range)>();
        foreach (var (a, b) in edges)
        {
            var ring = Math.Abs(a.Z - b.Z) < 1e-7;
            var angleA = Math.Atan2(a.Y, a.X);
            var angleB = Math.Atan2(b.Y, b.X);
            var station = ring ? a.Z : angleA;
            var range = ring ? new ParameterInterval(angleA, angleB) : new ParameterInterval(a.Z, b.Z);
            if (range.Length <= 1e-7)
                continue;
            for (var j = result.Count - 1; j >= 0; j--)
            {
                var old = result[j];
                if (old.Ring != ring || Math.Abs(old.Station - station) > 1e-7 ||
                    old.Range.Min > range.Max + 1e-7 || range.Min > old.Range.Max + 1e-7)
                    continue;
                range = range.Union(old.Range);
                result.RemoveAt(j);
            }
            result.Add((ring, station, range));
        }
        return result.OrderBy(piece => piece.Ring).ThenBy(piece => piece.Station).ThenBy(piece => piece.Range.Min).ToArray();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("legacy_procedural_blends", "TEDTOOLKIT_LEGACY_PROCEDURAL_BLENDS_REFERENCE");

    private static async Task<Brep> LoadArchived(string name) => LegacyBrepFileReader.Read(
        await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", $"curved_strip_join_{name}.smb")),
        LegacyDatabaseEncoding.BinaryLittleEndian);
}
