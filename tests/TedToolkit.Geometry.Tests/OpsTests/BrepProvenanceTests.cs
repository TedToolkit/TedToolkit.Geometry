namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BrepProvenanceTests
{
    [Test]
    public async Task Should_register_one_type_per_application_id_and_copy_immutable_face_and_edge_values()
    {
        var native = await Native();
        await Assert.That((ulong)native["registration"][0]).IsEqualTo(BrepProvenance.FirstApplicationId);
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var previous = new BrepProvenance(body).WithFace(new(0), new Tag(10));
        var attached = previous.WithFace(new(0), new Tag(11)).WithEdge(new(0), new Tag(12))
            .WithFace(new(0), new IndependentTag(19));
        var copy = attached.Copy();
        await Assert.That(ReferenceEquals(body, copy.Body)).IsFalse();
        await Assert.That(previous.GetFace<Tag>(new(0))!.Value).IsEqualTo(10);
        await Assert.That(copy.GetFace<Tag>(new(0))!.Value).IsEqualTo((int)native["copy"][0]);
        await Assert.That(copy.GetEdge<Tag>(new(0))!.Value).IsEqualTo((int)native["copy"][1]);
        await Assert.That(copy.GetFace<IndependentTag>(new(0))!.Value).IsEqualTo(19);
        await Assert.That(copy.GetFace<Tag>(new(1))).IsNull();
        await Assert.That(native["registration"][1]).IsEqualTo(1d);
        await Assert.That(() => attached.WithEdge(new(0), new Impostor())).Throws<ArgumentException>();
        await Assert.That(() => attached.WithEdge(new(0), new Reserved())).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => attached.GetEdge<Tag>(new(-1))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_call_source_rules_with_the_value_already_on_a_destination()
    {
        var native = await Native();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var input = new BrepProvenance(body).WithEdge(new(0), new Tag(2)).WithEdge(new(1), new Tag(5))
            .WithEdge(new(3), new Tag(3)).WithEdge(new(4), new Tag(7)).WithEdge(new(5), new Tag(0));
        BrepProvenanceEdit[] edits = [
            new(BrepProvenanceEditKind.Split, 0, 1), new(BrepProvenanceEditKind.Split, 0, 2),
            new(BrepProvenanceEditKind.Merge, 4, 3), new(BrepProvenanceEditKind.Merge, 5, 3),
        ];
        var moved = input.AfterStitch(body, Enumerable.Range(0, body.Faces.Length).ToArray(),
            [new(edits, Enumerable.Range(0, body.Edges.Length).ToArray(), [], [])]);
        foreach (var (key, start) in new[] { ("split", 0), ("merge", 3) })
        {
            var values = Enumerable.Range(start, 3).Select(i => (double)moved.GetEdge<Tag>(new(i))!.Value);
            await Assert.That(values.SequenceEqual(native[key])).IsTrue();
        }
        await Assert.That(input.GetEdge<Tag>(new(1))!.Value).IsEqualTo(5);
    }

    [Test]
    public async Task Should_apply_coincidence_once_per_edge_and_keep_the_destination_when_the_rule_returns_null()
    {
        var native = await Native();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var target = new BrepProvenance(body).WithFace(new(0), new Tag(9)).WithEdge(new(1), new Tag(8))
            .WithVertex(new(0), new Tag(9));
        var source = new BrepProvenance(body.Copy()).WithFace(new(0), new Tag(4))
            .WithEdge(new(0), new Tag(4)).WithEdge(new(1), new Tag(0)).WithVertex(new(0), new Tag(4));
        var result = target.CombineCoincident(source, 1e-8);
        double[] observed = [source.GetFace<Tag>(new(0))!.Value, result.GetFace<Tag>(new(0))!.Value, result.GetEdge<Tag>(new(0))!.Value];
        await Assert.That(observed.SequenceEqual(native["coincident"])).IsTrue();
        await Assert.That(result.GetEdge<Tag>(new(1))!.Value).IsEqualTo(8);
        await Assert.That(result.GetVertex<Tag>(new(0))!.Value).IsEqualTo((int)native["coincident"][1]);
        await Assert.That(target.GetFace<Tag>(new(0))!.Value).IsEqualTo(9);
        await Assert.That(ReferenceEquals(result.Body, body)).IsTrue();
        var shifted = new BrepProvenance(body.Translate(new(1, 0, 0)));
        await Assert.That(() => target.CombineCoincident(shifted, 1e-8)).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(true, "stitch-short-first")]
    [Arguments(false, "stitch-long-first")]
    public async Task Should_apply_split_and_merge_rules_in_the_order_of_a_real_sewing_edit(bool longFirst, string nativeCase)
    {
        var native = await Native();
        var first = Sheet(default, 1, 2);
        var second = Sheet(new(1, 0, 0), 1, 1);
        var assembled = BrepStitcher.Gather(longFirst ? [first, second] : [second, first]);
        var attached = new BrepProvenance(assembled).WithFace(new(0), new Tag(10)).WithFace(new(1), new Tag(11));
        for (var i = 0; i < assembled.Edges.Length; i++)
        {
            var edge = assembled.Edges[i];
            var a = assembled.GetVertex(edge.StartVertex!.Value).Point;
            var b = assembled.GetVertex(edge.EndVertex!.Value).Point;
            if (a.X == 1 && b.X == 1)
                attached = attached.WithEdge(new(i), new Tag(Math.Abs(a.Y - b.Y) > 1 ? 2 : 3));
        }
        var (sewn, closed) = BrepStitcher.StitchWithProvenance(attached, 1e-6);
        await Assert.That(closed).IsFalse();
        var tags = Enumerable.Range(0, sewn.Body.Edges.Length).Select(i => sewn.GetEdge<Tag>(new(i)))
            .OfType<Tag>().Select(tag => (double)tag.Value).Order().ToArray();
        // The two kernels choose opposite survivors for this equal-gap tie.
        // Reversing the native operand order puts the same edge in the survivor role.
        var expected = native[nativeCase];
        await Assert.That(tags.SequenceEqual(expected)).IsTrue()
            .Because($"expected [{string.Join(", ", expected)}], observed [{string.Join(", ", tags)}]");
        await Assert.That(sewn.GetFace<Tag>(new(0))!.Value).IsEqualTo(10);
        await Assert.That(sewn.GetFace<Tag>(new(1))!.Value).IsEqualTo(11);
        await Assert.That(sewn.Body.Edges.Length).IsEqualTo(BrepStitcher.StitchAtTolerance(assembled, 1e-6).Body.Edges.Length);
    }

    [Test]
    public async Task Should_discard_attributes_and_callbacks_from_an_unaccepted_sewing_trial()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var finPlane = new PlanarSurface3d(new(0, 0, 10), new(0, 1, 0), new(-1, 0, 0));
        var fin = BrepPrimitives.CreatePlanarRectangle(finPlane, new(0, 0, 10, 3));
        var body = BrepStitcher.Gather([cube, fin]);
        var source = new BrepProvenance(body);
        for (var i = 0; i < body.Edges.Length; i++)
            source = source.WithEdge(new(i), new IndependentTag(i));
        var (sewn, _) = BrepStitcher.StitchWithProvenance(source, 1e-6);
        await Assert.That(sewn.Body.Edges.Length).IsEqualTo(body.Edges.Length);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(sewn.GetEdge<IndependentTag>(new(i))!.Value).IsEqualTo(i);
    }

    [Test]
    public async Task Should_copy_and_remove_vertex_values_with_their_topology()
    {
        var native = await Native();
        var source = MarkVertices(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2));
        var copy = source.Copy();
        await CompareVertexTags(native["vertex-copy"], copy);
        await Assert.That(ReferenceEquals(source.Body, copy.Body)).IsFalse();
        var cut = source.RemoveFaces([FaceOn(source.Body, 0, 0), FaceOn(source.Body, 1, 0), FaceOn(source.Body, 2, 0)]);
        await CompareVertexTags(native["vertex-cut"], cut);
        await Assert.That(cut.Body.Vertices.Length).IsEqualTo(7);
        await Assert.That(cut.Body.CheckTopology()).IsEmpty();
        await CompareVertexTags(native["vertex-original"], source);
        await Assert.That(() => source.GetVertex<VertexCoverage>(new(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepProvenance.Gather([])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_gather_unique_snapshots_and_merge_the_two_values_on_each_sewn_vertex()
    {
        var native = await Native();
        var first = MarkVertices(Sheet(default, 1, 1)).WithFace(new(0), new Tag(51)).WithEdge(new(0), new Tag(53));
        var second = MarkVertices(Sheet(new(1, 0, 0), 1, 1), 4).WithFace(new(0), new Tag(52)).WithEdge(new(0), new Tag(54));
        var gathered = BrepProvenance.Gather([first, second, first]);
        await CompareVertexTags(native["vertex-gathered"], gathered);
        await Assert.That(gathered.GetFace<Tag>(new(1))!.Value).IsEqualTo(52);
        await Assert.That(gathered.GetEdge<Tag>(new(first.Body.Edges.Length))!.Value).IsEqualTo(54);

        var (sewn, closed) = BrepStitcher.StitchWithProvenance(gathered, 1e-6);

        await CompareVertexTags(native["vertex-sewn"], sewn);
        await CompareVertexTags(native["vertex-gathered"], gathered);
        await Assert.That(sewn.Body.CheckTopology()).IsEmpty();
        await Assert.That(closed).IsFalse();

        // A distinct application snapshot of the same geometry is also a distinct assembly member.
        var another = first.WithFace(new(0), new Tag(55));
        var coincident = BrepProvenance.Gather([first, another]);
        await Assert.That(coincident.Body.Faces.Length).IsEqualTo(2);
        await Assert.That(coincident.GetFace<Tag>(new(0))!.Value).IsEqualTo(51);
        await Assert.That(coincident.GetFace<Tag>(new(1))!.Value).IsEqualTo(55);
    }

    /// <summary>Keeps application values on their original entity IDs when independent placed copies are gathered.</summary>
    [Test]
    public async Task Should_transform_and_gather_attributed_components_with_their_original_values()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 5);
        var faceId = new BrepFaceId(2);
        var edgeId = new BrepEdgeId(4);
        var vertexId = new BrepVertexId(6);
        var faceTag = new Tag(101);
        var edgeTag = new Tag(102);
        var vertexTag = new Tag(103);
        var source = new BrepProvenance(body).WithFace(faceId, faceTag).WithEdge(edgeId, edgeTag).WithVertex(vertexId, vertexTag);
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).ToArray();
        var translated = Transform3d.Identity.Translate(new(10, 0, 0));
        var reflected = new Transform3d(new(-10, 0, 0), new(-1, 0, 0), new(0, 2, 0), new(0, 0, 1));

        var first = source.Transform(translated);
        var second = source.Copy().Transform(reflected);
        var assembled = BrepProvenance.Gather([first, second]);

        await Assert.That(ReferenceEquals(source.Body, body)).IsTrue();
        await Assert.That(ReferenceEquals(source, source.Transform(Transform3d.Identity))).IsTrue();
        await Assert.That(ReferenceEquals(first.Body, second.Body)).IsFalse();
        await Assert.That(body.Vertices.ToArray().Select(vertex => vertex.Point).SequenceEqual(points)).IsTrue();
        await Assert.That(first.Body.Vertices.ToArray().Select(vertex => vertex.Point)
            .SequenceEqual(points.Select(translated.Transform))).IsTrue();
        await Assert.That(second.Body.Vertices.ToArray().Select(vertex => vertex.Point)
            .SequenceEqual(points.Select(reflected.Transform))).IsTrue();
        await Assert.That(second.Body.GetEdge(edgeId).StartVertex).IsEqualTo(body.GetEdge(edgeId).StartVertex);
        await Assert.That(second.Body.GetEdge(edgeId).EndVertex).IsEqualTo(body.GetEdge(edgeId).EndVertex);
        await Assert.That(second.Body.CheckOutwardSolid().IsOutward).IsTrue();

        await Assert.That(assembled.Body.Faces.Length).IsEqualTo(2 * body.Faces.Length);
        await Assert.That(assembled.Body.Edges.Length).IsEqualTo(2 * body.Edges.Length);
        await Assert.That(assembled.Body.Vertices.Length).IsEqualTo(2 * body.Vertices.Length);
        await Assert.That(assembled.Body.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(assembled.Body.GetVolume()).IsEqualTo(90).Within(1e-8);
        await Assert.That(assembled.Body.GetVertex(vertexId).Point).IsEqualTo(first.Body.GetVertex(vertexId).Point);
        await Assert.That(assembled.Body.GetVertex(new(body.Vertices.Length + vertexId.Index)).Point)
            .IsEqualTo(second.Body.GetVertex(vertexId).Point);
        await CheckTags(source, 0, 0, 0);
        await CheckTags(first, 0, 0, 0);
        await CheckTags(second, 0, 0, 0);
        await CheckTags(assembled, 0, 0, 0);
        await CheckTags(assembled, body.Faces.Length, body.Edges.Length, body.Vertices.Length);

        async Task CheckTags(BrepProvenance snapshot, int faceOffset, int edgeOffset, int vertexOffset)
        {
            await Assert.That(ReferenceEquals(snapshot.GetFace<Tag>(new(faceOffset + faceId.Index)), faceTag)).IsTrue();
            await Assert.That(ReferenceEquals(snapshot.GetEdge<Tag>(new(edgeOffset + edgeId.Index)), edgeTag)).IsTrue();
            await Assert.That(ReferenceEquals(snapshot.GetVertex<Tag>(new(vertexOffset + vertexId.Index)), vertexTag)).IsTrue();
        }
    }

    [Test]
    [Arguments("vertex-cleanup-1", 1d)]
    [Arguments("vertex-cleanup-2", 2d)]
    public async Task Should_merge_a_removed_vertex_into_the_far_end_of_the_shorter_collinear_edge(string key, double seamX)
    {
        var native = await Native();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 2);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(seamX, -1, -1)), 4, 4, 4);
        var sections = ProtoTopologyManager.IntersectBodyFaces(box, cutter, 1e-5);
        var split = sections.Topology.ImprintFaceSections(sections.First, sections.Edges.AsSpan()).Body;
        var source = MarkVertices(split);
        await Assert.That(source.Body.Vertices.Length).IsEqualTo(12);

        var cleaned = source.RemoveRedundantTopology();

        await CompareVertexTags(native[key], cleaned);
        await Assert.That(cleaned.Body.Vertices.Length).IsEqualTo(8);
        await Assert.That(cleaned.Body.GetVolume()).IsEqualTo(12).Within(1e-8);
    }

    [Test]
    [Arguments("vertex-extracted", 0d)]
    [Arguments("vertex-offset", 1d)]
    public async Task Should_copy_vertex_values_onto_the_selected_face_and_move_them_with_the_offset(string key, double offset)
    {
        var native = await Native();
        var source = MarkVertices(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2));
        var (result, closed) = source.OffsetSurfaces([FaceOn(source.Body, 0, 2)], offset, 1e-6);
        await CompareVertexTags(native[key], result);
        await Assert.That(closed).IsFalse();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }

    private static BrepProvenance MarkVertices(Brep body, int start = 0)
    {
        var result = new BrepProvenance(body);
        var vertices = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .OrderBy(id => VertexKey(body.GetVertex(id).Point)).ToArray();
        for (var i = 0; i < vertices.Length; i++)
            result = result.WithVertex(vertices[i], new VertexCoverage(1 << (start + i)));
        return result;
    }

    private static async Task CompareVertexTags(double[] expected, BrepProvenance snapshot)
    {
        var observed = Enumerable.Range(0, snapshot.Body.Vertices.Length).Select(i =>
            (Point: VertexKey(snapshot.Body.GetVertex(new(i)).Point), Value: snapshot.GetVertex<VertexCoverage>(new(i))?.Value ?? 0))
            .OrderBy(row => row.Point).ThenBy(row => row.Value)
            .SelectMany(row => new double[] { row.Point.X, row.Point.Y, row.Point.Z, row.Value }).ToArray();
        await Assert.That(observed.SequenceEqual(expected)).IsTrue()
            .Because($"vertex tags expected [{string.Join(", ", expected)}], observed [{string.Join(", ", observed)}]");
    }

    private static (int X, int Y, int Z) VertexKey(Point3d point) =>
        (GridCoordinate(point.X), GridCoordinate(point.Y), GridCoordinate(point.Z));

    [Test]
    [Arguments("remove-adjacent", false)]
    [Arguments("remove-opposite", true)]
    public async Task Should_keep_attributes_only_on_the_surviving_face_and_edge_geometry(string key, bool opposite)
    {
        var native = await Native();
        var input = CreateTaggedBox();
        BrepFaceId[] faces = [FaceOn(input.Body, 0, 0), opposite ? FaceOn(input.Body, 0, 2) : FaceOn(input.Body, 2, 0)];

        var opened = input.RemoveFaces(faces);

        await Assert.That(opened.Body.CheckTopology()).IsEmpty();
        await Assert.That(opened.Body.IsManifoldSolid).IsFalse();
        await Assert.That(opened.Body.Edges.Length).IsEqualTo(opposite ? 12 : 11);
        await Assert.That(opened.Body.GetSurfaceArea()).IsEqualTo(16).Within(1e-8);
        await CompareTags(native, key, opened);
        await CompareTags(native, "selection-original", input);
        await Assert.That(input.Body.IsManifoldSolid).IsTrue();
        await Assert.That(() => input.RemoveFaces([faces[0], faces[0]])).Throws<ArgumentException>();
        await Assert.That(() => input.RemoveFaces([new(99)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => input.RemoveFaces(faces, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("extract-single", 0d, 1, "")]
    [Arguments("extract-adjacent", 0d, 2, "selection-adjacent")]
    [Arguments("extract-adjacent-reversed", 0d, 2, "selection-adjacent")]
    [Arguments("extract-closed", 0d, 6, "selection-closed")]
    [Arguments("offset-adjacent", 1d, 2, "")]
    public async Task Should_copy_face_values_and_apply_edge_rules_after_independent_offsets(string key, double distance,
        int faceCount, string separatelyGathered)
    {
        var native = await Native();
        var input = CreateTaggedBox();
        BrepFaceId[] selection = faceCount switch
        {
            1 => [FaceOn(input.Body, 0, 2)],
            2 => [FaceOn(input.Body, 1, 0), FaceOn(input.Body, 2, 0)],
            _ => Enumerable.Range(0, input.Body.Faces.Length).Select(index => new BrepFaceId(index))
                .OrderBy(face => BoundsKey(input.Body.GetFaceBounds(face, modelTolerance: 0))).ToArray(),
        };
        if (key == "extract-adjacent-reversed")
            Array.Reverse(selection);

        var (result, closed) = input.OffsetSurfaces(selection, distance, 1e-6);

        await Assert.That(closed).IsEqualTo(native[$"{key}-closed"].Single() == 1);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(result.Body.Faces.Length).IsEqualTo(faceCount);
        await Assert.That(result.Body.GetSurfaceArea()).IsEqualTo(4d * faceCount).Within(1e-8);
        if (separatelyGathered.Length == 0)
        {
            await CompareTags(native, key, result);
        }
        else
        {
            await CompareTags(native, $"{separatelyGathered}-after-stitch", result);
            await Assert.That(native[$"{key}-edges"].SequenceEqual(native[$"{separatelyGathered}-after-stitch-edges"])).IsTrue();
            await Assert.That(native[$"{separatelyGathered}-before-stitch-faces"]
                .SequenceEqual(native[$"{separatelyGathered}-after-stitch-faces"])).IsTrue();
            // The pinned bulk copy writes the first selected tag onto every copied face in this case.
            var firstTag = input.GetFace<Tag>(selection[0])!.Value;
            var bulkTags = native[$"{key}-faces"].Chunk(7).Select(row => row[6]);
            await Assert.That(bulkTags.All(tag => tag == firstTag)).IsTrue();
        }
        await CompareTags(native, "selection-original", input);
        await Assert.That(() => input.OffsetSurfaces([], distance, 1e-6)).Throws<ArgumentException>();
        await Assert.That(() => input.OffsetSurfaces(selection, double.NaN, 1e-6)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => input.OffsetSurfaces(selection, distance, 0)).Throws<ArgumentOutOfRangeException>();
    }

    private static BrepProvenance CreateTaggedBox()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var input = new BrepProvenance(body);
        var faces = Enumerable.Range(0, body.Faces.Length).OrderBy(i => BoundsKey(body.GetFaceBounds(new(i), modelTolerance: 0))).ToArray();
        var edges = Enumerable.Range(0, body.Edges.Length).OrderBy(i => BoundsKey(GetEdgeBounds(body, new(i)))).ToArray();
        for (var i = 0; i < faces.Length; i++)
            input = input.WithFace(new(faces[i]), new Tag(i + 1));
        for (var i = 0; i < edges.Length; i++)
            input = input.WithEdge(new(edges[i]), new Tag(i + 1));
        return input;
    }

    private static BrepFaceId FaceOn(Brep body, int axis, double coordinate)
    {
        return Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var extent = body.GetFaceBounds(id, modelTolerance: 0);
            var interval = axis switch { 0 => extent.X, 1 => extent.Y, _ => extent.Z };
            return Math.Abs(interval.Min - coordinate) < 1e-8 && Math.Abs(interval.Max - coordinate) < 1e-8;
        });
    }

    private static Bounds3d GetEdgeBounds(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        return new(body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point);
    }

    private static (int X0, int Y0, int Z0, int X1, int Y1, int Z1) BoundsKey(Bounds3d bounds) =>
        (GridCoordinate(bounds.Min.X), GridCoordinate(bounds.Min.Y), GridCoordinate(bounds.Min.Z),
            GridCoordinate(bounds.Max.X), GridCoordinate(bounds.Max.Y), GridCoordinate(bounds.Max.Z));

    private static int GridCoordinate(double coordinate)
    {
        var integer = Math.Round(coordinate);
        if (!(Math.Abs(coordinate - integer) < 1e-8))
            throw new InvalidOperationException($"Expected an integer fixture coordinate, observed {coordinate}.");
        return (int)integer;
    }

    private static async Task CompareTags(IReadOnlyDictionary<string, double[]> native, string key, BrepProvenance snapshot)
    {
        var body = snapshot.Body;
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i =>
            (Bounds: BoundsKey(body.GetFaceBounds(new(i), modelTolerance: 0)), Value: snapshot.GetFace<Tag>(new(i))?.Value ?? 0));
        var edges = Enumerable.Range(0, body.Edges.Length).Select(i =>
            (Bounds: BoundsKey(GetEdgeBounds(body, new(i))), Value: snapshot.GetEdge<Tag>(new(i))?.Value ?? 0));
        foreach (var (name, rows) in new[] { ("faces", faces), ("edges", edges) })
        {
            var observed = rows.OrderBy(row => row.Bounds).ThenBy(row => row.Value).SelectMany(row =>
            {
                var (x0, y0, z0, x1, y1, z1) = row.Bounds;
                return new double[] { x0, y0, z0, x1, y1, z1, row.Value };
            }).ToArray();
            var expected = native[$"{key}-{name}"];
            await Assert.That(observed.SequenceEqual(expected)).IsTrue()
                .Because($"{key} {name} expected [{string.Join(", ", expected)}], observed [{string.Join(", ", observed)}]");
        }
    }

    private static Brep Sheet(Point3d start, double width, double height) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(start, new(1, 0, 0), new(0, 1, 0)), new(0, 0, width, height));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("brep_provenance", "TEDTOOLKIT_BREP_PROVENANCE_REFERENCE");

    private sealed record Tag(int Value) : IBrepProvenance<Tag>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 51;
        public Tag? Split(Tag? child) => Value == 0 ? null : new(Value * 10 + (child?.Value ?? 0));
        public Tag? Merge(Tag? survivor) => Value == 0 ? null : new((survivor?.Value ?? 0) * 100 + Value);
        public Tag? Coincident(Tag? survivor) => Value == 0 ? null : new((survivor?.Value ?? 0) * 1000 + Value);
    }

    private sealed record IndependentTag(int Value) : IBrepProvenance<IndependentTag>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 52;
        public IndependentTag? Split(IndependentTag? child) => throw new InvalidOperationException("A discarded trial must not split provenance.");
        public IndependentTag? Merge(IndependentTag? survivor) => throw new InvalidOperationException("A discarded trial must not merge provenance.");
        public IndependentTag? Coincident(IndependentTag? survivor) => null;
    }

    private sealed record VertexCoverage(int Value) : IBrepProvenance<VertexCoverage>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 55;
        public VertexCoverage Split(VertexCoverage? child) => this;
        public VertexCoverage Merge(VertexCoverage? survivor) => new(Value | (survivor?.Value ?? 0));
        public VertexCoverage Coincident(VertexCoverage? survivor) => Merge(survivor);
    }

    private sealed record Impostor : IBrepProvenance<Impostor>
    {
        public static ulong Id => Tag.Id;
        public Impostor? Split(Impostor? child) => null;
        public Impostor? Merge(Impostor? survivor) => null;
        public Impostor? Coincident(Impostor? survivor) => null;
    }

    private sealed record Reserved : IBrepProvenance<Reserved>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId - 1;
        public Reserved? Split(Reserved? child) => null;
        public Reserved? Merge(Reserved? survivor) => null;
        public Reserved? Coincident(Reserved? survivor) => null;
    }
}
