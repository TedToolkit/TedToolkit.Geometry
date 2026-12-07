namespace TedToolkit.Geometry.Tests;

internal sealed class PreparedBrepFaceQueriesTests
{
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Compares original-chart locations, typed boundary IDs, and the source and entity tolerance roles with Rust.</summary>
    [Test]
    [Arguments("interior")]
    [Arguments("hole")]
    [Arguments("edge")]
    [Arguments("vertex")]
    [Arguments("outer")]
    [Arguments("off-chart")]
    [Arguments("vertex-source")]
    [Arguments("vertex-owner")]
    [Arguments("edge-face")]
    [Arguments("edge-source")]
    [Arguments("edge-owner")]
    public async Task Should_match_the_prepared_face_classification(string scenario)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_face_queries",
            "TEDTOOLKIT_PREPARED_FACE_QUERIES_REFERENCE");
        var prepared = CreateFace().PrepareFaceQueries(Face);
        var row = reference[scenario];
        var result = prepared.ClassifyUv(new(row[0], row[1]), row[2]);
        var expected = (int)row[3] switch
        {
            100 => BrepFacePointLocation.Outside,
            102 => BrepFacePointLocation.Interior,
            103 => BrepFacePointLocation.Edge,
            104 => BrepFacePointLocation.Vertex,
            _ => throw new InvalidOperationException("The native face location is unknown."),
        };
        await Assert.That(result.Location).IsEqualTo(expected);
        await Assert.That(result.Edge?.Index).IsEqualTo(expected == BrepFacePointLocation.Edge ? (int?)row[4] : null);
        await Assert.That(result.Vertex?.Index).IsEqualTo(expected == BrepFacePointLocation.Vertex ? (int?)row[4] : null);
        if (expected == BrepFacePointLocation.Interior)
            await Assert.That(prepared.Face.Index).IsEqualTo((int)row[4]);
        await Assert.That(prepared.ZoneTolerance).IsEqualTo(reference["face-zone"].Single());
    }

    /// <summary>Keeps caller mutations to one tree from affecting another tree or subsequent face classification.</summary>
    [Test]
    public async Task Should_build_independent_trees_with_the_prepared_trim_classification()
    {
        var body = CreateFace();
        var prepared = body.PrepareFaceQueries(Face);
        var a = prepared.CreateSubdivisionTree(domain: new Bounds2d(3.5, 2.5, 4.5, 3.5));
        var b = prepared.CreateSubdivisionTree(domain: new Bounds2d(3.5, 2.5, 4.5, 3.5));
        var hole = prepared.CreateSubdivisionTree(domain: new Bounds2d(1.5, 2.5, 2.5, 3.5));
        var rim = prepared.CreateSubdivisionTree(domain: new Bounds2d(.9, 2.5, 1.1, 3.5));
        a.Root!.Data!.Classification = SurfaceNodeClassification.Outside;

        await Assert.That(b.Root!.Data!.Classification).IsEqualTo(SurfaceNodeClassification.Inside);
        await Assert.That(ReferenceEquals(b.Root.Data.Face, body.GetFace(Face))).IsTrue();
        await Assert.That(hole.Root!.Data!.Classification).IsEqualTo(SurfaceNodeClassification.Outside);
        await Assert.That(hole.Root.Data.Face).IsNull();
        await Assert.That(rim.Root!.Data!.Classification).IsEqualTo(SurfaceNodeClassification.Boundary);
        await Assert.That(prepared.ClassifyUv(new(4, 3)).Location).IsEqualTo(BrepFacePointLocation.Interior);
    }

    /// <summary>Returns early results from an incomplete snapshot and refuses to synthesize missing trims.</summary>
    [Test]
    public async Task Should_require_authored_trim_geometry_only_when_the_query_reaches_the_loops()
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_face_queries",
            "TEDTOOLKIT_PREPARED_FACE_QUERIES_REFERENCE");
        var native = reference["missing-trims"];
        await Assert.That(native).IsEquivalentTo([100d, 104d, 1d]);
        var prepared = CreateFace(loopWithMissingTrim: 0).PrepareFaceQueries(Face);
        await Assert.That(prepared.ClassifyUv(new(-3, 4)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(prepared.ClassifyUv(default).Vertex).IsEqualTo(new BrepVertexId(0));
        await Assert.That(() => prepared.ClassifyUv(new(4, 3))).Throws<ArithmeticException>();
        await Assert.That(() => prepared.CreateSubdivisionTree()).Throws<ArithmeticException>();

        var missingHole = CreateFace(loopWithMissingTrim: 1).PrepareFaceQueries(Face);
        await Assert.That(missingHole.ClassifyUv(new(11, 4)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(() => missingHole.ClassifyUv(new(4, 3))).Throws<ArithmeticException>();
    }

    /// <summary>Rejects invalid IDs and inputs and checks cancellation before building the optional tree.</summary>
    [Test]
    public async Task Should_validate_the_face_query_and_honor_tree_cancellation()
    {
        var body = CreateFace();
        var prepared = body.PrepareFaceQueries(Face);
        await Assert.That(() => body.PrepareFaceQueries(new(1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => prepared.ClassifyUv(new(double.NaN, 1))).Throws<ArgumentException>();
        await Assert.That(() => prepared.ClassifyUv(new(1, 1), -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => prepared.CreateSubdivisionTree(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Uses the first loop occurrence when two vertices are within the source tolerance.</summary>
    [Test]
    public async Task Should_use_the_loop_order_when_its_start_has_a_higher_vertex_id()
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_face_queries",
            "TEDTOOLKIT_PREPARED_FACE_QUERIES_REFERENCE");
        var native = reference["vertex-order"];
        var result = CreateFace(rotateOuterLoop: true).PrepareFaceQueries(Face).ClassifyUv(new(5, 0), 5.1);
        await Assert.That(native[0]).IsEqualTo(104d);
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(result.Location).IsEqualTo(BrepFacePointLocation.Vertex);
        await Assert.That(result.Vertex).IsEqualTo(new BrepVertexId((int)native[1]));
    }

    private static Brep CreateFace(int? loopWithMissingTrim = null, bool rotateOuterLoop = false)
    {
        var body = BrepFaceLoopValidationTests.MakeFace(0);
        var faces = body.Faces.ToArray();
        var edges = body.Edges.ToArray();
        var vertices = body.Vertices.ToArray();
        var loops = body.Loops.ToArray();
        faces[0] = faces[0].WithTolerance(2e-4);
        edges[1] = edges[1] with { Tolerance = 5e-3 };
        vertices[0] = vertices[0] with { Tolerance = 1e-2 };
        if (loopWithMissingTrim is { } index)
        {
            var uses = loops[index].Edges.ToArray();
            uses[0] = uses[0] with { ParameterCurve = null! };
            loops[index] = new(uses);
        }
        if (rotateOuterLoop)
        {
            var uses = loops[0].Edges;
            loops[0] = new BrepLoop([.. uses[1..], uses[0]]);
        }
        return new(vertices, edges, loops, faces, body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
