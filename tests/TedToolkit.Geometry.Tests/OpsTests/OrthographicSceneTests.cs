using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicSceneTests
{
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
