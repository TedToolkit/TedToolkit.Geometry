using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicSceneTests
{
    private const double ConeFoldCenter = .6085;

    [Test]
    [Arguments("box")]
    [Arguments("sphere")]
    [Arguments("placements")]
    public async Task Should_project_the_same_placed_source_geometry_and_visibility_as_solidcore(string name)
    {
        var native = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            [$"projected-scene-{name}"];
        await Assert.That(Frame3d.TryCreate(default, new(native[0], native[1], native[2]),
            new(native[3], native[4], native[5]), out var view)).IsTrue();
        var definition = name switch
        {
            "box" => BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2),
            "sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 2),
            _ => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2),
        };
        var placed = Frame3d.Identity.Translate(new(3, -1, 2));
        await Assert.That(Frame3d.TryCreate(placed.Origin, new(0, 1, 0), new(-1, 0, 0), out var turned)).IsTrue();
        OrthographicPlacementRecord[] placements = name switch
        {
            "sphere" => [new(0, FrameConverter.ToRecord(placed))],
            "placements" => [new(0, FrameConverter.ToRecord(Frame3d.Identity)), new(0, FrameConverter.ToRecord(turned))],
            _ => [new(0, FrameConverter.ToRecord(Frame3d.Identity))],
        };
        var output = OrthographicSceneOperations.Project([BrepConverter.ToRecord(definition)], placements, FrameConverter.ToRecord(view));
        await Assert.That(output.Lines.Length).IsEqualTo((int)native[6]);
        await Assert.That(output.UnsupportedFaces.Length).IsEqualTo((int)native[7]);
        await Assert.That(output.Lines.Select(line => line.Placement).SequenceEqual(output.Lines.Select(line => line.Placement).Order()))
            .IsTrue();

        var unmatched = output.Lines.ToList();
        for (var i = 8; i < native.Length;)
        {
            var placement = (int)native[i++];
            var silhouette = native[i++] == 1;
            var tangent = native[i++] == 1;
            var length = (int)native[i++] * 8;
            var matches = native.AsSpan(i, length).ToArray().Chunk(8).ToArray();
            i += length;
            var index = unmatched.FindIndex(line => line.Placement == placement && SourceMatches(line.Source, silhouette, tangent) &&
                Matches(line.Pieces, matches));
            await Assert.That(index).IsGreaterThanOrEqualTo(0).Because($"{name} must match the pinned track " +
                string.Join(" / ", matches.Select(row => string.Join(", ", row))));
            var match = unmatched[index];
            if (match.Source is OrthographicSceneSource.Edge edge)
            {
                var original = definition.GetEdge(edge.Id).Interval;
                await Assert.That(match.Pieces[0].Interval.Min).IsEqualTo(original.Min).Within(2e-8);
                await Assert.That(match.Pieces[^1].Interval.Max).IsEqualTo(original.Max).Within(2e-8);
            }
            unmatched.RemoveAt(index);
        }
        if (name == "sphere")
        {
            var line = output.Lines.Single();
            await Assert.That(line.Source).IsEqualTo(new OrthographicSceneSource.Silhouette(new(0)));
            var piece = line.Pieces.Single();
            var circle = (PlanarCurvePiece.Circle)PlanarProfileConverter.ToKernel(piece.Geometry.Single());
            await Assert.That(circle.Center.DistanceTo(new(3, 1))).IsLessThan(1e-10);
            await Assert.That(circle.Radius).IsEqualTo(2d);
            await Assert.That(piece.Accuracy).IsTypeOf<CurveAccuracyRecord.Analytic>();
            await Assert.That(piece.MaximumSampledDeviation).IsNull();

            using var wire = JsonDocument.Parse(JsonSerializer.Serialize(piece));
            await Assert.That(wire.RootElement.GetProperty(nameof(OrthographicScenePieceRecord.Accuracy)).GetProperty("kind").GetString())
                .IsEqualTo("analytic");
        }
    }

    [Test]
    [Arguments(.01, true)]
    [Arguments(-.01, true)]
    [Arguments(1e-6, true)]
    [Arguments(-1e-6, true)]
    [Arguments(.01, false)]
    [Arguments(-.01, false)]
    public async Task Should_certify_the_nappe_of_a_folded_rational_cone(double minimum, bool clamped)
    {
        // hlr/tests.rs::a_spline_on_a_double_cone_is_recognised_only_on_one_side_of_the_tip.
        // Multiply a unit rational quarter circle at Z = 1 by h(v) = (v - center)^2 + minimum.
        var patch = ReadFoldedConePatch(minimum, clamped);
        await Assert.That(patch.ControlPoints[1].Z).IsLessThan(0);
        var lowest = patch.Evaluate(.5, ConeFoldCenter);
        await Assert.That(lowest.Z).IsEqualTo(minimum).Within(1e-14);
        await Assert.That(double.Hypot(lowest.X, lowest.Y)).IsEqualTo(Math.Abs(minimum)).Within(1e-14);

        var cone = BrepPrimitives.CreateRectangularSplineSheet(patch, null);
        await Assert.That(Frame3d.TryCreateFromStep(default, new(1, -1, 0), new(0, 0, 1), out var view)).IsTrue();
        var witness = CreateConeWitness(view, .1);
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var drawing = OrthographicSceneOperations.Project([BrepConverter.ToRecord(cone), BrepConverter.ToRecord(witness)],
            [new(0, identity), new(1, identity)], FrameConverter.ToRecord(view));
        var contour = drawing.Lines.Where(line => line.Source is OrthographicSceneSource.Silhouette).ToArray();
        if (minimum < 0)
        {
            await Assert.That(drawing.UnsupportedFaces.Single()).IsEqualTo(new OrthographicUnsupportedFace(0, new(0)));
            await Assert.That(contour.Length).IsEqualTo(0);
            await CheckWitness(drawing, 1, OrthographicVisibility.Uncertain);
            return;
        }

        await Assert.That(drawing.UnsupportedFaces.Length).IsEqualTo(0);
        var generator = contour.Single();
        await Assert.That(generator.Placement).IsEqualTo(0);
        await Assert.That(generator.Source).IsEqualTo(new OrthographicSceneSource.Silhouette(new(0)));
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var piece in generator.Pieces)
        {
            await Assert.That(piece.Accuracy).IsTypeOf<CurveAccuracyRecord.Analytic>();
            var segment = (PlanarCurvePiece.Segment)PlanarProfileConverter.ToKernel(piece.Geometry.Single());
            var line = (ProfileLine)segment.Geometry;
            await Assert.That(line.Start.X + line.Start.Y).IsEqualTo(0).Within(1e-9);
            await Assert.That(line.End.X + line.End.Y).IsEqualTo(0).Within(1e-9);
            low = Math.Min(low, Math.Min(line.Start.X, line.End.X));
            high = Math.Max(high, Math.Max(line.Start.X, line.End.X));
        }
        await Assert.That(low).IsEqualTo(minimum).Within(1e-8);
        await Assert.That(high).IsEqualTo(ConeFoldCenter * ConeFoldCenter + minimum).Within(2e-7);
        await CheckWitness(drawing, 1, OrthographicVisibility.Hidden);
    }

    [Test]
    public async Task Should_use_the_retained_root_of_a_trimmed_folded_cone()
    {
        var patch = ReadFoldedConePatch(.01, clamped: true);
        // At height .1 the source stations are .3085 and .9085. Author the trims on the
        // latter branch and keep the original support, which still contains both stations.
        const double trimStart = .7;
        var trimmed = BrepPrimitives.CreateRectangularSplineSheet(patch.Extract(new(0, trimStart, 1, 1)), null);
        var sourceFace = trimmed.GetFace(new(0));
        var fullChartFace = new BrepFace(patch, sourceFace.Loops.ToArray(), sourceFace.FirstSideIsReversed);
        var cone = new Brep(trimmed.Vertices.ToArray(), trimmed.Edges.ToArray(), trimmed.Loops.ToArray(),
            [fullChartFace], trimmed.Shells.ToArray(), trimmed.Regions.ToArray());
        await Assert.That(Frame3d.TryCreateFromStep(default, new(1, -1, 0), new(0, 0, 1), out var view)).IsTrue();
        var kept = CreateConeWitness(view, .1);
        var belowTrim = CreateConeWitness(view, .015);
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var drawing = OrthographicSceneOperations.Project(
            [BrepConverter.ToRecord(cone), BrepConverter.ToRecord(kept), BrepConverter.ToRecord(belowTrim)],
            [new(0, identity), new(1, identity), new(2, identity)], FrameConverter.ToRecord(view));
        await Assert.That(drawing.UnsupportedFaces.Length).IsEqualTo(0);
        var generator = drawing.Lines.Single(line => line.Source is OrthographicSceneSource.Silhouette);
        var points = generator.Pieces.SelectMany(piece => piece.Geometry).Select(value =>
            (ProfileLine)((PlanarCurvePiece.Segment)PlanarProfileConverter.ToKernel(value)).Geometry).ToArray();
        await Assert.That(points.Min(line => Math.Min(line.Start.X, line.End.X))).IsEqualTo(patch.Evaluate(.5, trimStart).Z).Within(1e-8);
        await Assert.That(points.Max(line => Math.Max(line.Start.X, line.End.X))).IsEqualTo(patch.Evaluate(.5, 1).Z).Within(1e-8);
        await CheckWitness(drawing, 1, OrthographicVisibility.Hidden);
        await CheckWitness(drawing, 2, OrthographicVisibility.Visible);
    }

    [Test]
    public async Task Should_keep_an_unprepared_higher_degree_fold_as_a_potential_occluder()
    {
        var patch = ReadFoldedConePatch(.01, clamped: true).ElevateDegreeV(3);
        var support = new ConeSurface3d(Frame3d.Identity, 0, Math.PI / 4);
        await Assert.That(patch.LiesOnAnalyticSupport(support)).IsTrue();
        await Assert.That(OrthographicConeChart.TryPrepare(patch, support, patch.ActiveSurfaceBounds, out _)).IsFalse();
        var cone = BrepPrimitives.CreateRectangularSplineSheet(patch, null);
        await Assert.That(Frame3d.TryCreateFromStep(default, new(1, -1, 0), new(0, 0, 1), out var view)).IsTrue();
        var witness = CreateConeWitness(view, .1);
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var drawing = OrthographicSceneOperations.Project([BrepConverter.ToRecord(cone), BrepConverter.ToRecord(witness)],
            [new(0, identity), new(1, identity)], FrameConverter.ToRecord(view));
        await Assert.That(drawing.UnsupportedFaces.Single()).IsEqualTo(new OrthographicUnsupportedFace(0, new(0)));
        await Assert.That(drawing.Lines.Any(line => line.Source is OrthographicSceneSource.Silhouette)).IsFalse();
        await CheckWitness(drawing, 1, OrthographicVisibility.Uncertain);
    }

    [Test]
    public async Task Should_report_unresolved_azimuth_on_a_positive_cone_near_its_tip()
    {
        // An exact dyadic fold lets the nappe proof establish positivity at this height.
        var patch = ReadFoldedConePatch(1e-11, clamped: true, center: .5);
        var support = new ConeSurface3d(Frame3d.Identity, 0, Math.PI / 4);
        await Assert.That(patch.LiesOnAnalyticSupport(support)).IsTrue();
        var prepared = OrthographicConeChart.TryPrepare(patch, support, patch.ActiveSurfaceBounds, out var chart);
        await Assert.That(prepared).IsTrue();
        if (chart is null)
            throw new InvalidOperationException("The positive quadratic fold must admit the specialized chart.");
        var near = patch.Evaluate(.5, .5);
        await Assert.That(near.Z).IsGreaterThan(0d);
        var witnesses = new SurfacePointDrop[OrthographicConeChart.MaximumWitnessCount];
        var resolved = chart.TryFindWitnesses(near, 1e-14, witnesses, out var count);
        await Assert.That(resolved).IsFalse();
        await Assert.That(count).IsEqualTo(0);

        // These two points are provably outside the height interval or the angular patch, respectively.
        resolved = chart.TryFindWitnesses(default, 1e-14, witnesses, out count);
        await Assert.That(resolved).IsTrue();
        await Assert.That(count).IsEqualTo(0);
        resolved = chart.TryFindWitnesses(new(-.1 / Math.Sqrt(2), -.1 / Math.Sqrt(2), .1), 1e-14, witnesses, out count);
        await Assert.That(resolved).IsTrue();
        await Assert.That(count).IsEqualTo(0);

        var cone = BrepPrimitives.CreateRectangularSplineSheet(patch, null);
        await Assert.That(Frame3d.TryCreateFromStep(default, new(1, -1, 0), new(0, 0, 1), out var view)).IsTrue();
        var witness = CreateConeWitness(view, .1);
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var drawing = OrthographicSceneOperations.Project([BrepConverter.ToRecord(cone), BrepConverter.ToRecord(witness)],
            [new(0, identity), new(1, identity)], FrameConverter.ToRecord(view));
        await Assert.That(drawing.UnsupportedFaces.Single()).IsEqualTo(new OrthographicUnsupportedFace(0, new(0)));
        await Assert.That(drawing.Lines.Any(line => line.Source is OrthographicSceneSource.Silhouette)).IsFalse();
        await CheckWitness(drawing, 1, OrthographicVisibility.Hidden);
    }

    private static BSplineSurface ReadFoldedConePatch(double minimum, bool clamped, double center = ConeFoldCenter)
    {
        var first = center * center + minimum;
        var middle = first - center;
        var last = first + 1 - 2 * center;
        double[] heights = clamped ? [first, middle, last] : [2 * first - middle, middle, 2 * last - middle];
        double[] knots = clamped ? [0, 0, 0, 1, 1, 1] : [-2, -1, 0, 1, 2, 3];
        return BSplineSurface.CreateUnclamped(2, 2,
            [.. heights.Select(h => new Point3d(h, 0, h)), .. heights.Select(h => new Point3d(h, h, h)),
             .. heights.Select(h => new Point3d(0, h, h))], [0, 0, 0, 1, 1, 1], knots,
            [1, 1, 1, Math.Sqrt(.5), Math.Sqrt(.5), Math.Sqrt(.5), 1, 1, 1]);
    }

    private static Brep CreateConeWitness(Frame3d view, double height)
    {
        // These rays enter the quarter cone around azimuth pi/6, away from its side trims and silhouette.
        var origin = new Point3d(height * Math.Sqrt(3) / 2, height / 2, height).Along(view.ZAxis, -.15)
            .Along(view.XAxis, -.0005).Along(view.YAxis, -.0005);
        return BrepPrimitives.CreatePlanarRectangle(view.Translate(origin.OffsetFrom(default)), .001, .001);
    }

    private static async Task CheckWitness(OrthographicSceneProjectionRecord drawing, int placement, OrthographicVisibility state)
    {
        var edges = drawing.Lines.Where(line => line.Placement == placement).ToArray();
        await Assert.That(edges.Length).IsEqualTo(4);
        await Assert.That(edges.All(line => !line.Pieces.IsEmpty && line.Pieces.All(piece => piece.Visibility == state))).IsTrue();
    }

    [Test]
    public async Task Should_omit_smooth_join_edges_only_when_requested_and_report_excluded_freeform_faces()
    {
        var flat = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(-1, 0, 0)), 1, 1);
        var rising = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var curved = BrepPrimitives.CreateRectangularSplineSheet(rising, null);
        var body = BrepStitcher.StitchAndOrient([flat, curved]);
        OrthographicPlacement[] placements = [new(0)];
        var standard = OrthographicScene.Project([body], placements, Frame3d.Identity);
        var omitted = OrthographicScene.Project([body], placements, Frame3d.Identity, new(OmitTangentEdges: true));
        var tangent = standard.Lines.Single(line => line.Source is OrthographicSceneSource.Edge { IsTangent: true });
        await Assert.That(omitted.Lines.Length).IsEqualTo(standard.Lines.Length - 1);
        await Assert.That(omitted.Lines.All(line => line.Source != tangent.Source)).IsTrue();
        await Assert.That(standard.UnsupportedFaces.Single().Placement).IsEqualTo(0);
        var included = OrthographicScene.Project([body], placements, Frame3d.Identity, new(IncludeFreeform: true));
        await Assert.That(included.UnsupportedFaces.Length).IsEqualTo(0);
        await Assert.That(() => OrthographicScene.Project([body], [new(7)], Frame3d.Identity))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => OrthographicScene.Project([body], placements, Frame3d.Identity, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Checks the precision of directly projected line sources, including their collapsed point images.</summary>
    [Test]
    public async Task Should_report_analytic_accuracy_for_direct_lines_and_their_point_images()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2);
        var view = FrameConverter.ToRecord(Frame3d.Identity);
        var output = OrthographicSceneOperations.Project([BrepConverter.ToRecord(body)], [new(0, view)], view);
        var linePieces = output.Lines
            .Where(line => line.Source is OrthographicSceneSource.Edge source && body.GetEdge(source.Id).Curve is LineSegment3d)
            .SelectMany(line => line.Pieces).ToArray();
        var axialPieces = output.Lines.Where(line => line.Source is OrthographicSceneSource.Edge source &&
            body.GetEdge(source.Id).Curve is LineSegment3d segment &&
            segment.Start.X == segment.End.X && segment.Start.Y == segment.End.Y)
            .SelectMany(line => line.Pieces).ToArray();
        await Assert.That(axialPieces.Length).IsGreaterThan(0);
        await Assert.That(linePieces.Length).IsGreaterThan(axialPieces.Length);
        await Assert.That(linePieces.All(piece => piece.Accuracy is CurveAccuracyRecord.Analytic)).IsTrue();
        await Assert.That(axialPieces.All(piece => piece.Geometry is [PlanarCurvePieceRecord.Point])).IsTrue();

        using var wire = JsonDocument.Parse(JsonSerializer.Serialize(axialPieces[0]));
        await Assert.That(wire.RootElement.GetProperty(nameof(OrthographicScenePieceRecord.Accuracy)).GetProperty("kind").GetString())
            .IsEqualTo("analytic");
    }

    /// <summary>Retains analytic accuracy on clipped arcs of a rigidly placed spherical face.</summary>
    [Test]
    public async Task Should_report_analytic_accuracy_for_a_placed_spherical_arc()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 6, 10, 65);
        await Assert.That(Frame3d.TryCreate(new(3, -1, 2), new(0, 1, 0), new(-1, 0, 0), out var placement)).IsTrue();
        var output = OrthographicSceneOperations.Project([BrepConverter.ToRecord(sphere)], [new(0, FrameConverter.ToRecord(placement))],
            FrameConverter.ToRecord(Frame3d.Identity));
        var pieces = output.Lines.Where(line => line.Source is OrthographicSceneSource.Silhouette).SelectMany(line => line.Pieces).ToArray();

        await Assert.That(pieces.Length).IsGreaterThan(0);
        foreach (var piece in pieces)
        {
            await Assert.That(piece.Accuracy).IsTypeOf<CurveAccuracyRecord.Analytic>();
            var arc = (PlanarCurvePiece.Arc)PlanarProfileConverter.ToKernel(piece.Geometry.Single());
            await Assert.That(arc.Center.DistanceTo(new(3, -1))).IsLessThan(1e-10);
            await Assert.That(arc.Start.DistanceTo(arc.Center)).IsEqualTo(6d).Within(1e-10);
        }
    }

    /// <summary>Leaves circular geometry unclassified when the accepted view axes shear the spherical silhouette.</summary>
    [Test]
    public async Task Should_omit_analytic_accuracy_for_a_sphere_in_a_nearly_orthogonal_view()
    {
        const double shear = 5e-13;
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var view = identity with { YAxis = new(shear, 1, 0) };
        var kernelView = FrameConverter.ToKernel(view);
        await Assert.That(kernelView.XAxis.Dot(kernelView.YAxis)).IsEqualTo(shear);
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 2));
        var output = OrthographicSceneOperations.Project([sphere], [new(0, identity)], view);
        var line = output.Lines.Single();
        await Assert.That(line.Source).IsEqualTo(new OrthographicSceneSource.Silhouette(new(0)));
        var piece = line.Pieces.Single();
        var circle = (PlanarCurvePiece.Circle)PlanarProfileConverter.ToKernel(piece.Geometry.Single());

        await Assert.That(circle.Center).IsEqualTo(default(Point2d));
        await Assert.That(circle.Radius).IsEqualTo(2d);
        await Assert.That(piece.Accuracy).IsNull();
    }

    /// <summary>Omits the wire accuracy of a sampled silhouette even when its face carries a sphere label.</summary>
    [Test]
    public async Task Should_omit_unclassified_silhouette_accuracy_from_json()
    {
        var reference = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            ["freeform-silhouette-full"];
        await Assert.That(Frame3d.TryCreate(default, new(reference[0], reference[1], reference[2]),
            new(reference[3], reference[4], reference[5]), out var view)).IsTrue();
        var bowl = BrepConverter.ToRecord(TrimmedFaceSilhouetteTests.HoledBowl(withHole: false));
        var identity = FrameConverter.ToRecord(Frame3d.Identity);
        var mislabeled = bowl with { Faces = [bowl.Faces.Single() with { SurfaceLabel = new SphereSurfaceRecord(identity, 2) }] };
        var output = OrthographicSceneOperations.Project([mislabeled], [new(0, identity)], FrameConverter.ToRecord(view),
            new(IncludeFreeform: true));
        var silhouette = output.Lines.Single(line => line.Source is OrthographicSceneSource.Silhouette);
        await Assert.That(silhouette.Pieces.Length).IsGreaterThan(0);
        await Assert.That(silhouette.Pieces.All(piece => piece.MaximumSampledDeviation is >= 0)).IsTrue();
        await Assert.That(silhouette.Pieces.All(piece => piece.Accuracy is null)).IsTrue();

        using var wire = JsonDocument.Parse(JsonSerializer.Serialize(silhouette.Pieces[0]));
        await Assert.That(wire.RootElement.TryGetProperty(nameof(OrthographicScenePieceRecord.Accuracy), out _)).IsFalse();
    }

    private static bool SourceMatches(OrthographicSceneSource source, bool silhouette, bool tangent) =>
        silhouette ? source is OrthographicSceneSource.Silhouette :
            source is OrthographicSceneSource.Edge edge && edge.IsTangent == tangent;

    private static bool Matches(IReadOnlyList<OrthographicScenePieceRecord> actual, double[][] expected)
    {
        if (actual.Count != expected.Length)
            return false;
        var reverseSum = expected[0][0] + expected[^1][1];
        return Enumerable.Range(0, actual.Count).All(i => MatchesPiece(actual[i], expected[i], false, reverseSum)) ||
            Enumerable.Range(0, actual.Count).All(i => MatchesPiece(actual[i], expected[^(i + 1)], true, reverseSum));
    }

    private static bool MatchesPiece(OrthographicScenePieceRecord actual, double[] expected, bool reverse, double reverseSum)
    {
        var min = reverse ? reverseSum - expected[1] : expected[0];
        var max = reverse ? reverseSum - expected[0] : expected[1];
        if (!Near(actual.Interval.Min, min) || !Near(actual.Interval.Max, max) ||
            actual.Visibility != (OrthographicVisibility)expected[2])
            return false;
        if (expected[3] != 1)
            return actual.Geometry.Length > 0;
        var a = new Point2d(expected[4], expected[5]);
        var b = new Point2d(expected[6], expected[7]);
        if (reverse)
            (a, b) = (b, a);
        return actual.Geometry.Length == 1 && PlanarProfileConverter.ToKernel(actual.Geometry[0]) switch
        {
            PlanarCurvePiece.Segment { Geometry: ProfileLine line } => Near(line.Start.DistanceTo(a), 0) && Near(line.End.DistanceTo(b), 0),
            PlanarCurvePiece.Point point => Near(point.Position.DistanceTo(a), 0) && Near(point.Position.DistanceTo(b), 0),
            _ => false,
        };
    }

    private static bool Near(double first, double second) => Math.Abs(first - second) < 2e-6;
}
