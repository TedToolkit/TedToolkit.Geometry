namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BooleanProvenanceTests
{
    [Test]
    public async Task Should_keep_both_cap_values_through_coincident_curved_boundary_cleanup()
    {
        const double tolerance = 5e-6;
        var lower = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 2, 10, 85);
        var upper = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 1)), 2, 2, 35, 110);
        var rules = new SplitCounts();
        var first = new BrepProvenance(lower).WithFace(FindCap(lower, 0), new Label(101, true, rules));
        var second = new BrepProvenance(upper).WithFace(FindCap(upper, 3), new Label(201, true, rules));

        var expected = await SolidCoreReference.ReadObservations("legacy_procedural_blends", "TEDTOOLKIT_LEGACY_PROCEDURAL_BLENDS_REFERENCE");
        var result = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, tolerance);

        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(result.Body.GetVolume()).IsEqualTo(expected["overlapping-cylinder-sectors"][2]).Within(1e-7);
        await Assert.That(result.GetFace<Label>(FindCap(result.Body, 0))?.Value).IsEqualTo(101);
        await Assert.That(result.GetFace<Label>(FindCap(result.Body, 3))?.Value).IsEqualTo(201);

        static BrepFaceId FindCap(Brep body, double z) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
        {
            var bounds = body.GetFaceBounds(id, modelTolerance: 0);
            return Math.Abs(bounds.Min.Z - z) <= 1e-8 && Math.Abs(bounds.Max.Z - z) <= 1e-8;
        });
    }

    [Test]
    public async Task Should_imprint_a_solid_and_dispatch_the_face_and_edge_splits()
    {
        var native = await ReadNative();
        var splits = new SplitCounts();
        var stock = TaggedBox(default, 2, 100, splits);
        var tool = Box(new(1, -1, -1), 4);

        var result = stock.Imprint(tool, 1e-5);

        await Compare(native, "imprint", result, compareOrigins: true);
        await Assert.That(splits.Faces).IsEqualTo(4);
        await Assert.That(splits.Edges).IsEqualTo(8);
        var edgeChildren = Enumerable.Range(0, result.Body.Edges.Length).Select(i => result.GetEdge<Label>(new(i))?.Value ?? 0)
            .Where(value => value >= 1000).Order().Select(value => (double)value);
        var nativeChildren = native["imprint-edges"].Where((value, i) => i % 7 == 6 && value >= 1000).Order();
        await Assert.That(edgeChildren.SequenceEqual(nativeChildren)).IsTrue();
        await Assert.That(result.Body.GetVolume()).IsEqualTo(8).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(stock.Body.Faces.Length).IsEqualTo(6);
        await Assert.That(stock.Body.Edges.Length).IsEqualTo(12);
        await Assert.That(() => stock.Imprint(tool, tolerance: 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => stock.Imprint(tool, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("imprint-identical", 0d, 0d, 0d, 0, 0)]
    [Arguments("imprint-opposed", 2d, 0d, 0d, 0, 0)]
    [Arguments("imprint-edge-contact", 2d, 2d, 0d, 0, 0)]
    [Arguments("imprint-point-contact", 2d, 2d, 2d, 0, 0)]
    [Arguments("imprint-partial", 1d, 0d, 0d, 4, 8)]
    [Arguments("imprint-partial-opposed", 2d, 1d, 0d, 1, 4)]
    public async Task Should_imprint_planar_contacts_and_preserve_stock_material(string key, double x, double y, double z,
        int faceSplits, int edgeSplits)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var stock = TaggedBox(default, 2, 100, rules);
        var tool = Box(new(x, y, z), 2);

        var result = stock.Imprint(tool, 1e-5);

        await Compare(native, key, result, compareOrigins: faceSplits > 0, compareSplitPayloads: true);
        await Assert.That(rules.Faces).IsEqualTo(faceSplits);
        await Assert.That(rules.Edges).IsEqualTo(edgeSplits);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(8).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        if (faceSplits == 0)
            await Assert.That(ReferenceEquals(result, stock)).IsTrue();
    }

    [Test]
    [Arguments("imprint-sheet-overlap", 2d, 0d, 4)]
    [Arguments("imprint-sheet-inset", 4d, 1d, 0)]
    public async Task Should_partition_coplanar_sheets_without_removing_the_stock_surface(string key, double size,
        double toolY, int edgeSplits)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, size, size);
        var stock = TagBody(sheet, 100, rules);
        var toolFrame = Frame3d.Identity.Translate(new(1, toolY, 0));
        var tool = BrepPrimitives.CreatePlanarRectangle(toolFrame, 2, 2);

        var result = stock.Imprint(tool);
        var geometry = sheet.Imprint(tool);

        await Compare(native, key, result, compareOrigins: true, compareSplitPayloads: true);
        await Assert.That(rules.Faces).IsEqualTo(1);
        await Assert.That(rules.Edges).IsEqualTo(edgeSplits);
        await Assert.That(geometry.Faces.Length).IsEqualTo(result.Body.Faces.Length);
        await Assert.That(geometry.Edges.Length).IsEqualTo(result.Body.Edges.Length);
        await Assert.That(geometry.Vertices.Length).IsEqualTo(result.Body.Vertices.Length);
        var area = Enumerable.Range(0, geometry.Faces.Length).Sum(i => geometry.GetFaceArea(new(i)));
        await Assert.That(area).IsEqualTo(size * size).Within(1e-8);
        await Assert.That(geometry.CheckTopology()).IsEmpty();
    }

    [Test]
    [Arguments("imprint-saddle-identical", 0d, 0d, 1d, 1d, false, 0, 0)]
    [Arguments("imprint-saddle-strip", .5, 0d, 1d, 1d, false, 1, 4)]
    [Arguments("imprint-saddle-inset", .25, .25, .75, .75, false, 1, 0)]
    [Arguments("imprint-saddle-swapped", .5, 0d, 1d, 1d, true, 1, 4)]
    [Arguments("imprint-saddle-parabolic", .5, 0d, 1d, 1d, false, 1, 4)]
    public async Task Should_imprint_trim_boundaries_on_a_shared_curved_support(string key,
        double minU, double minV, double maxU, double maxV, bool swapped, int faceSplits, int edgeSplits)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var parabolic = key == "imprint-saddle-parabolic";
        var support = parabolic
            ? new BSplineSurface(1, 2, [new(0, 0, 0), new(0, 2, 0), new(0, 4, 0), new(4, 0, 0), new(4, 2, 0), new(4, 4, 16)],
                [0, 0, 1, 1], [0, 0, 0, 1, 1, 1])
            : new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 4, 0), new(4, 0, 0), new(4, 4, 16)],
                [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(support);
        var tool = swapped ? BrepPrimitives.CreateSurfaceSheet(support.SwapUV(), new Bounds2d(minV, minU, maxV, maxU))
            : BrepPrimitives.CreateSurfaceSheet(support, new Bounds2d(minU, minV, maxU, maxV));
        var stock = TagBody(sheet, 100, rules);

        var result = stock.Imprint(tool);

        await Compare(native, key, result, compareOrigins: edgeSplits != 0, compareSplitPayloads: true, vertexBounds: true);
        await Assert.That(rules.Faces).IsEqualTo(faceSplits);
        await Assert.That(rules.Edges).IsEqualTo(edgeSplits);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        var area = Enumerable.Range(0, result.Body.Faces.Length).Sum(i => result.Body.GetFaceArea(new(i)));
        await Assert.That(area).IsEqualTo(sheet.GetFaceArea(new(0))).Within(2e-5);
        if (parabolic)
        {
            var section = Enumerable.Range(0, result.Body.Edges.Length)
                .Where(i => result.GetEdge<Label>(new(i)) is null).Select(i => result.Body.GetEdge(new(i))).Single();
            var midpoint = section.Curve.Evaluate(section.Interval.Midpoint);
            await Assert.That(midpoint.X).IsEqualTo(2).Within(1e-8);
            await Assert.That(midpoint.Y).IsEqualTo(2).Within(1e-8);
            await Assert.That(midpoint.Z).IsEqualTo(2).Within(1e-8);
        }
    }

    [Test]
    [Arguments("imprint-disk-identical", 0d, 5d, 0, 0)]
    [Arguments("imprint-disk-inset", 0d, 2d, 1, 0)]
    [Arguments("imprint-disk-overlap", 6d, 5d, 1, 4)]
    public async Task Should_imprint_coincident_circular_boundaries(string key, double shift, double radius, int faceSplits, int edgeSplits)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 5);
        var tool = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity.Translate(new(shift, 0, 0)), radius);
        var stock = TagBody(disk, 100, rules);

        var result = stock.Imprint(tool, 1e-5);

        await Compare(native, key, result, compareOrigins: edgeSplits != 0, compareSplitPayloads: true, vertexBounds: true);
        await Assert.That(rules.Faces).IsEqualTo(faceSplits);
        await Assert.That(rules.Edges).IsEqualTo(edgeSplits);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        var areas = Enumerable.Range(0, result.Body.Faces.Length).Select(i => result.Body.GetFaceArea(new(i))).ToArray();
        await Assert.That(areas.Sum()).IsEqualTo(25 * Math.PI).Within(1e-5);
        if (areas.Length > 1)
        {
            var small = shift == 0 ? radius * radius * Math.PI : 50 * Math.Acos(.6) - 24;
            await Assert.That(areas.Min()).IsEqualTo(small).Within(1e-5);
        }
    }

    [Test]
    [Arguments("transverse-union", BrepBooleanOperation.Union, 15d)]
    [Arguments("transverse-intersection", BrepBooleanOperation.Intersection, 1d)]
    [Arguments("transverse-difference", BrepBooleanOperation.Difference, 7d)]
    public async Task Should_split_then_select_the_values_on_transverse_boolean_boundaries(string key, BrepBooleanOperation operation,
        double volume)
    {
        var native = await ReadNative();
        var splits = new SplitCounts();
        var first = TaggedBox(default, 2, 100, splits);
        var second = TaggedBox(new(1, 1, 1), 2, 200, splits);

        var result = BrepProvenance.Boolean(first, second, operation, 1e-5);

        await Compare(native, key, result, compareOrigins: true);
        await Assert.That(splits.Faces).IsEqualTo(6);
        await Assert.That(splits.Edges).IsEqualTo(12);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(volume).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(first.Body.IsManifoldSolid && second.Body.IsManifoldSolid).IsTrue();
    }

    [Test]
    [Arguments("contained-difference", BrepBooleanOperation.Difference, 4d, 1d, 1d, 1d, 63d)]
    [Arguments("separate-union", BrepBooleanOperation.Union, 2d, 2d, 4d, 0d, 16d)]
    [Arguments("identical-union", BrepBooleanOperation.Union, 2d, 2d, 0d, 0d, 8d)]
    [Arguments("opposed-difference", BrepBooleanOperation.Difference, 2d, 2d, 2d, 0d, 8d)]
    public async Task Should_preserve_the_exact_values_of_unsplit_boolean_entities(string key, BrepBooleanOperation operation,
        double firstSize, double secondSize, double x, double yz, double volume)
    {
        var native = await ReadNative();
        var splits = new SplitCounts();
        var first = TaggedBox(default, firstSize, 100, splits);
        var second = TaggedBox(new(x, yz, yz), secondSize, 200, splits);

        var result = BrepProvenance.Boolean(first, second, operation, 1e-5);

        await Compare(native, key, result, compareOrigins: false);
        await Assert.That(splits.Faces + splits.Edges).IsEqualTo(0);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(volume).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
    }

    [Test]
    [Arguments("opposed-union", 2d, 0d, 0d, 2d, 2d)]
    [Arguments("opposed-union-reversed", -2d, 0d, 0d, 2d, 2d)]
    [Arguments("opposed-union-y", 0d, 2d, 0d, 2d, 2d)]
    [Arguments("opposed-union-z", 0d, 0d, 2d, 2d, 2d)]
    [Arguments("opposed-long-first", 3d, 0d, 0d, 3d, 2d)]
    [Arguments("opposed-long-second", 2d, 0d, 0d, 2d, 3d)]
    [Arguments("opposed-sparse-union", 2d, 0d, 0d, 2d, 2d)]
    public async Task Should_merge_the_values_of_joined_planar_edges_and_vertices(string key, double x, double y, double z,
        double firstLength, double secondLength)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var first = TaggedBox(default, 2, 100, rules, firstLength, IsEndFace,
            point => key != "opposed-sparse-union" || point.X != 2 || point.Z != 0);
        var second = TaggedBox(new(x, y, z), 2, 200, rules, secondLength, IsEndFace);

        var result = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, 1e-5);

        await Compare(native, key, result, compareOrigins: false, omitMergedFaces: true);
        await Assert.That(rules.Merges).IsEqualTo(8);
        await Assert.That(rules.Faces + rules.Edges).IsEqualTo(0);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(4 * (firstLength + secondLength)).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();

        bool IsEndFace(Bounds3d bounds) => x != 0 ? bounds.Min.X == bounds.Max.X
            : y != 0 ? bounds.Min.Y == bounds.Max.Y : bounds.Min.Z == bounds.Max.Z;
    }

    [Test]
    public async Task Should_refuse_unresolved_face_order_before_dispatching_planar_merge_rules()
    {
        var rules = new SplitCounts();
        var first = TaggedBox(default, 2, 100, rules);
        var second = TaggedBox(new(2, 0, 0), 2, 200, rules);

        await Assert.That(() => BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, 1e-5))
            .Throws<NotSupportedException>();
        await Assert.That(rules.Faces + rules.Edges + rules.Merges).IsEqualTo(0);
    }

    [Test]
    [Arguments("coplanar-difference", 1d, 0d, BrepBooleanOperation.Difference, 4d)]
    [Arguments("coplanar-intersection", 1d, 0d, BrepBooleanOperation.Intersection, 4d)]
    [Arguments("coplanar-reversed-difference", -1d, 0d, BrepBooleanOperation.Difference, 4d)]
    [Arguments("coplanar-reversed-intersection", -1d, 0d, BrepBooleanOperation.Intersection, 4d)]
    [Arguments("coplanar-corner-intersection", 1d, 1d, BrepBooleanOperation.Intersection, 2d)]
    public async Task Should_select_imprinted_coplanar_fragments_and_copy_retained_mate_values(string key,
        double x, double y, BrepBooleanOperation operation, double volume)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var first = TaggedBox(default, 2, 100, rules);
        var second = TaggedBox(new(x, y, 0), 2, 200, rules);

        var result = BrepProvenance.Boolean(first, second, operation, 1e-5);

        await Compare(native, key, result, compareOrigins: true);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(volume).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(rules.Faces > 0 && rules.Edges > 0 && rules.Merges == 0).IsTrue();
        var toolEdges = Enumerable.Range(0, second.Body.Edges.Length).Select(i => BoundsKey(EdgeBounds(second.Body, i))).ToHashSet();
        var nativeCopies = native[$"{key}-edges"].Chunk(7)
            .Where(row => row[6] is >= 201 and <= 212 && toolEdges.Contains(
                ((int)row[0], (int)row[1], (int)row[2], (int)row[3], (int)row[4], (int)row[5]))).ToArray();
        await Assert.That(nativeCopies.Length).IsGreaterThan(0);
        foreach (var row in nativeCopies)
        {
            var id = Enumerable.Range(0, result.Body.Edges.Length).Single(i => BoundsKey(EdgeBounds(result.Body, i)) ==
                ((int)row[0], (int)row[1], (int)row[2], (int)row[3], (int)row[4], (int)row[5]));
            await Assert.That(result.GetEdge<Label>(new(id))!.Value).IsEqualTo((int)row[6]);
        }
    }

    [Test]
    [Arguments("opposed-crease-union", .5, false)]
    [Arguments("opposed-mixed-crease-union", 0d, true)]
    public async Task Should_keep_application_values_on_angled_planar_interfaces(string key, double zShear, bool mergesFaces)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var first = TagBody(Box(default, 2), 100, rules, IsUnmergedFace);
        var sheared = Box(default, 2).Transform(new(new(2, 0, 0), new(1, .5, zShear), new(0, 1, 0), new(0, 0, 1)));
        var second = TagBody(sheared, 200, rules, IsUnmergedFace);

        var result = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, 1e-5);

        await Compare(native, key, result, compareOrigins: false, omitMergedFaces: mergesFaces, vertexBounds: true);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(16).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(rules.Merges + rules.Faces + rules.Edges).IsEqualTo(0);

        bool IsUnmergedFace(Bounds3d bounds) => !mergesFaces || bounds.Min.Z != bounds.Max.Z;
    }

    [Test]
    [Arguments("opposed-partial-difference", 2d, 2d, 1d, 0d, 4, 3)]
    [Arguments("opposed-reverse-difference", 2d, -2d, -1d, 0d, 4, 3)]
    [Arguments("opposed-y-difference", 2d, 0d, 2d, 1d, 4, 3)]
    [Arguments("opposed-z-difference", 2d, -1d, 0d, -2d, 4, 3)]
    [Arguments("opposed-inset-difference", 4d, 2d, 1d, 1d, 0, 1)]
    public async Task Should_replay_the_splits_and_merges_of_a_rejoined_planar_contact(string key, double stockWidth,
        double x, double y, double z, int edgeSplits, int merges)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, stockWidth, stockWidth);
        var first = TagBody(body, 100, rules);
        var second = TaggedBox(new(x, y, z), 2, 200, rules);

        var result = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Difference, 1e-5);

        await Compare(native, key, result, compareOrigins: false, vertexBounds: true);
        await Assert.That(ReferenceEquals(body, result.Body)).IsTrue();
        await Assert.That(rules.Faces).IsEqualTo(1);
        await Assert.That(rules.Edges).IsEqualTo(edgeSplits);
        await Assert.That(rules.Merges).IsEqualTo(merges);
        var originalValues = Enumerable.Range(0, body.Faces.Length).Select(i => first.GetFace<Label>(new(i))!.Value).Order();
        await Assert.That(originalValues.SequenceEqual(Enumerable.Range(101, 6))).IsTrue();
    }

    [Test]
    [Arguments("opposed-partial-union", 2d, 0d, true, true)]
    [Arguments("opposed-offset-union", 2d, 1d, false, true)]
    [Arguments("opposed-inset-union", 4d, 1d, false, false)]
    public async Task Should_carry_the_exterior_tags_after_removing_a_partial_opposed_interface(string key, double stockWidth,
        double toolZ, bool mergesCoplanarSides, bool compareOrigins)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, stockWidth, stockWidth);
        var first = TagBody(body, 100, rules, IsUnmergedFace);
        var second = TagBody(Box(new(2, 1, toolZ), 2), 200, rules, IsUnmergedFace);

        var result = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, 1e-5);

        await Compare(native, key, result, compareOrigins, omitMergedFaces: mergesCoplanarSides, vertexBounds: true);
        await Assert.That(result.Body.GetVolume()).IsEqualTo(2 * stockWidth * stockWidth + 8).Within(1e-8);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await Assert.That(rules.Faces).IsGreaterThan(0);
        await Assert.That(rules.Merges).IsEqualTo(0);

        bool IsUnmergedFace(Bounds3d bounds) => !mergesCoplanarSides || bounds.Min.Z != bounds.Max.Z;
    }

    [Test]
    [Arguments("rim-crease", 0)]
    [Arguments("rim-crease-reversed", 0)]
    [Arguments("rim-crease-sparse", 0)]
    [Arguments("rim-crease-walls", 0)]
    [Arguments("rim-frusta-crease", 0)]
    [Arguments("rim-contact-difference", 0)]
    [Arguments("rim-smooth-cylinder", 1)]
    [Arguments("rim-smooth-cylinder-reversed", 1)]
    [Arguments("rim-smooth-cylinder-walls", 1)]
    [Arguments("rim-smooth-equal", 1)]
    [Arguments("rim-smooth-cone", 1)]
    [Arguments("rim-smooth-annulus", 2)]
    [Arguments("rim-shifted-crease", 0)]
    [Arguments("rim-shifted-crease-sparse", 0)]
    [Arguments("rim-shifted-crease-walls", 0)]
    [Arguments("rim-shifted-cylinder", 1)]
    [Arguments("rim-shifted-cylinder-walls", 1)]
    [Arguments("rim-shifted-cylinder-reversed", 1)]
    [Arguments("rim-shifted-cylinder-reversed-walls", 1)]
    [Arguments("rim-shifted-annulus", 2)]
    public async Task Should_carry_application_values_at_matched_round_caps(string key, int mergedWalls)
    {
        var native = await ReadNative();
        var rules = new SplitCounts();
        var origin = Frame3d.Identity;
        var end = origin.Translate(new(0, 0, 2));
        var (stock, tool, volumeOverPi) = key switch
        {
            "rim-frusta-crease" => (BrepPrimitives.CreateCone(origin, 2, 3, 2), BrepPrimitives.CreateCone(end, 3, 1, 4), 30d),
            "rim-smooth-cone" => (BrepPrimitives.CreateCone(origin, 2, 3, 2), BrepPrimitives.CreateCone(end, 3, 5, 4), 78d),
            "rim-smooth-annulus" or "rim-shifted-annulus" => (BrepPrimitives.CreateCylindricalBox(origin, 2, 2, 3, 0, 360),
                BrepPrimitives.CreateCylindricalBox(end, 4, 2, 3, 0, 360), 30d),
            "rim-smooth-equal" => (BrepPrimitives.CreateCylinder(origin, 3, 2), BrepPrimitives.CreateCylinder(end, 3, 2), 36d),
            _ when mergedWalls > 0 => (BrepPrimitives.CreateCylinder(origin, 3, 2), BrepPrimitives.CreateCylinder(end, 3, 4), 54d),
            _ => (BrepPrimitives.CreateCylinder(origin, 3, 2), BrepPrimitives.CreateCone(end, 3, 1, 4), 106d / 3),
        };
        var shifted = key.StartsWith("rim-shifted-", StringComparison.Ordinal);
        var reversed = key.Contains("-reversed", StringComparison.Ordinal);
        if (shifted)
            tool = tool.Rotate(default, new(0, 0, 1), Math.PI / 2);
        if (reversed)
            (stock, tool) = (tool, stock);
        var onlyWalls = key.EndsWith("-walls", StringComparison.Ordinal);
        var sparseRim = key.EndsWith("-sparse", StringComparison.Ordinal);
        var first = TagBody(stock, 100, rules, IncludeFace, p => !onlyWalls && (key != "rim-crease-sparse" || p.Z != 2),
            vertexBounds: true, includeEdge: bounds => !onlyWalls &&
                (!sparseRim || bounds.Min.Z != 2 || bounds.Max.Z != 2));
        var second = TagBody(tool, 200, rules, IncludeFace, _ => !onlyWalls, vertexBounds: true, includeEdge: _ => !onlyWalls);
        var isDifference = key == "rim-contact-difference";
        var result = BrepProvenance.Boolean(first, second,
            isDifference ? BrepBooleanOperation.Difference : BrepBooleanOperation.Union, 1e-5);

        // Reusing one application ID across entity kinds can alias a boundary value
        // onto a copied native wall. Wall-only tags verify the native face callbacks.
        await Compare(native, key, result, compareOrigins: false, vertexBounds: true, compareWallValues: isDifference || onlyWalls);
        var primaryWalls = WallValues(first);
        var otherWalls = WallValues(second);
        var expectedWallValues = isDifference ? primaryWalls : mergedWalls == 0
            ? [.. primaryWalls.Concat(otherWalls)]
            : primaryWalls.Zip(otherWalls, (survivor, source) => 100 * survivor + source).ToArray();
        if (shifted && mergedWalls > 0)
            for (var i = 0; i < expectedWallValues.Length; i++)
                expectedWallValues[i] *= reversed || mergedWalls == 2 && i == 0 ? 1001 : 110;
        await Assert.That(WallValues(result).Order().SequenceEqual(expectedWallValues.Order())).IsTrue();
        if (shifted)
        {
            var rows = Enumerable.Range(0, result.Body.Edges.Length).Select(i =>
            {
                var edge = result.Body.GetEdge(new(i));
                var mid = edge.Curve.Evaluate(edge.Interval.Midpoint);
                return (BoundsKey(EdgeBounds(result.Body, i)), Sector(mid.X), Sector(mid.Y), result.GetEdge<Label>(new(i))?.Value ?? 0);
            }).Order().SelectMany(row =>
            {
                var (x0, y0, z0, x1, y1, z1) = row.Item1;
                return new double[] { x0, y0, z0, x1, y1, z1, row.Item2, row.Item3, row.Item4 };
            }).ToArray();
            var edgeSites = native[$"{key}-edge-sites"];
            await Assert.That(rows.SequenceEqual(edgeSites)).IsTrue()
                .Because($"{key} rim sides expected [{string.Join(", ", edgeSites)}], observed [{string.Join(", ", rows)}]");
            await Assert.That(rules.Merges).IsEqualTo(mergedWalls * (onlyWalls ? 2 : reversed ? 3 : 4));
            await Assert.That(rules.Faces).IsEqualTo(mergedWalls);
            await Assert.That(rules.Edges).IsEqualTo(onlyWalls ? 0 : mergedWalls > 0 ? 5 * mergedWalls : sparseRim ? 2 : 4);
        }
        else
        {
            await Assert.That(rules.Merges).IsEqualTo(mergedWalls * (onlyWalls ? 1 : 3));
            await Assert.That(rules.Faces + rules.Edges).IsEqualTo(0);
        }
        await Assert.That(result.Body.GetVolume(relativeTolerance: 1e-9)).IsEqualTo((isDifference ? 18d : volumeOverPi) * Math.PI)
            .Within(2e-7);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();

        bool IncludeFace(Bounds3d bounds) => !onlyWalls || bounds.Min.Z != bounds.Max.Z;
        static int Sector(double coordinate) => Math.Abs(coordinate) < 1e-8 ? 0 : Math.Sign(coordinate);
        static int[] WallValues(BrepProvenance shell) => Enumerable.Range(0, shell.Body.Faces.Length)
            .Select(i => (Id: new BrepFaceId(i), Bounds: FaceVertexBounds(shell.Body, new(i))))
            .Where(face => face.Bounds.Min.Z != face.Bounds.Max.Z).OrderBy(face => double.Hypot(face.Bounds.Max.X, face.Bounds.Max.Y))
            .Select(face => shell.GetFace<Label>(face.Id)!.Value).ToArray();
    }

    [Test]
    public async Task Should_refuse_an_unrecorded_coplanar_merge_before_dispatching_application_rules()
    {
        var splits = new SplitCounts();
        var first = TaggedBox(default, 2, 100, splits);
        var second = TaggedBox(new(1, 0, 0), 2, 200, splits);
        await Assert.That(() => BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, 1e-5))
            .Throws<NotSupportedException>();
        await Assert.That(splits.Faces + splits.Edges).IsEqualTo(0);
        await Assert.That(Brep.Boolean(first.Body, second.Body, BrepBooleanOperation.Union).GetVolume()).IsEqualTo(12).Within(1e-8);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("boolean_provenance", "TEDTOOLKIT_BOOLEAN_PROVENANCE_REFERENCE");

    private static Brep Box(Point3d point, double size, double? length = null) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(point.OffsetFrom(default)), length ?? size, size, size);

    private static BrepProvenance TaggedBox(Point3d point, double size, int start, SplitCounts splits,
        double? length = null, Func<Bounds3d, bool>? includeFace = null, Func<Point3d, bool>? includeVertex = null) =>
        TagBody(Box(point, size, length), start, splits, includeFace, includeVertex);

    private static BrepProvenance TagBody(Brep body, int start, SplitCounts splits,
        Func<Bounds3d, bool>? includeFace = null, Func<Point3d, bool>? includeVertex = null, bool vertexBounds = false,
        Func<Bounds3d, bool>? includeEdge = null)
    {
        var result = new BrepProvenance(body);
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i => (Id: new BrepFaceId(i),
                Bounds: vertexBounds ? FaceVertexBounds(body, new(i)) : body.GetFaceBounds(new(i), modelTolerance: 0)))
            .OrderBy(face => BoundsKey(face.Bounds)).ToArray();
        var edges = Enumerable.Range(0, body.Edges.Length).OrderBy(i => BoundsKey(EdgeBounds(body, i))).ToArray();
        var vertices = Enumerable.Range(0, body.Vertices.Length).OrderBy(i => PointKey(body.GetVertex(new(i)).Point)).ToArray();
        for (var i = 0; i < faces.Length; i++)
            if (includeFace is null || includeFace(faces[i].Bounds))
                result = result.WithFace(faces[i].Id, new Label(start + i + 1, true, splits));
        for (var i = 0; i < edges.Length; i++)
            if (includeEdge is null || includeEdge(EdgeBounds(body, edges[i])))
                result = result.WithEdge(new(edges[i]), new Label(start + i + 1, false, splits));
        for (var i = 0; i < vertices.Length; i++)
            if (includeVertex is null || includeVertex(body.GetVertex(new(vertices[i])).Point))
                result = result.WithVertex(new(vertices[i]), new Label(start + i + 1, false, splits));
        return result;
    }

    private static async Task Compare(IReadOnlyDictionary<string, double[]> native, string key, BrepProvenance snapshot,
        bool compareOrigins, bool omitMergedFaces = false, bool compareSplitPayloads = false, bool vertexBounds = false,
        bool compareWallValues = true)
    {
        var body = snapshot.Body;
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i =>
            (BoundsKey(vertexBounds ? FaceVertexBounds(body, new(i)) : body.GetFaceBounds(new(i), modelTolerance: 0)),
                Value: snapshot.GetFace<Label>(new(i))?.Value ?? 0));
        var edges = Enumerable.Range(0, body.Edges.Length).Select(i =>
            (BoundsKey(EdgeBounds(body, i)), Value: snapshot.GetEdge<Label>(new(i))?.Value ?? 0));
        foreach (var (entity, rows) in new[] { ("faces", faces), ("edges", edges) })
        {
            var splitFactor = entity == "edges" ? 20 : 10;
            var observed = rows.Order().SelectMany(row =>
            {
                var (x0, y0, z0, x1, y1, z1) = row.Item1;
                var value = !compareWallValues && entity == "faces" && z0 != z1 ? 0
                    : compareOrigins ? Origin(row.Value, splitFactor) : row.Value;
                return new double[] { x0, y0, z0, x1, y1, z1, value };
            }).ToArray();
            var raw = native[$"{key}-{entity}"];
            var expected = raw.Select((value, i) =>
                i % 7 == 6 && !compareWallValues && entity == "faces" && raw[i - 4] != raw[i - 1] ? 0 :
                i % 7 == 6 && omitMergedFaces && entity == "faces" && value >= 10000 ? 0 :
                compareOrigins && i % 7 == 6 ? Origin((int)value, splitFactor) : value).ToArray();
            await Assert.That(observed.SequenceEqual(expected)).IsTrue()
                .Because($"{key} {entity} expected [{string.Join(", ", expected)}], observed [{string.Join(", ", observed)}]");
            if (compareSplitPayloads)
            {
                var values = rows.Select(row => (double)row.Value).Order();
                var referenceValues = native[$"{key}-{entity}"].Where((_, i) => i % 7 == 6).Order();
                await Assert.That(values.SequenceEqual(referenceValues)).IsTrue()
                    .Because($"{key} {entity} split payloads differ from the native values");
            }
        }
        var vertexRows = Enumerable.Range(0, body.Vertices.Length).Select(i =>
            (PointKey(body.GetVertex(new(i)).Point), Value: snapshot.GetVertex<Label>(new(i))?.Value ?? 0))
            .Order().SelectMany(row => new double[] { row.Item1.X, row.Item1.Y, row.Item1.Z, row.Value }).ToArray();
        await Assert.That(vertexRows.SequenceEqual(native[$"{key}-vertices"])).IsTrue()
            .Because($"{key} vertices expected [{string.Join(", ", native[$"{key}-vertices"])}], observed [{string.Join(", ", vertexRows)}]");
    }

    // The kernels keep different sides under the original ID on these splits.
    // Test values encode the source by a single face callback or two successive edge callbacks.
    private static int Origin(int value, int splitFactor)
    {
        while (value >= 1000)
            value /= splitFactor;
        return value;
    }

    private static Bounds3d EdgeBounds(Brep body, int index)
    {
        var edge = body.GetEdge(new(index));
        return new(body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point);
    }

    private static Bounds3d FaceVertexBounds(Brep body, BrepFaceId face)
    {
        var bounds = Bounds3d.Empty;
        foreach (var edge in body.GetFaceEdgeIds(face))
            bounds = bounds.Union(EdgeBounds(body, edge.Index));
        return bounds;
    }

    private static (int X0, int Y0, int Z0, int X1, int Y1, int Z1) BoundsKey(Bounds3d bounds)
    {
        var (x0, y0, z0) = PointKey(bounds.Min);
        var (x1, y1, z1) = PointKey(bounds.Max);
        return (x0, y0, z0, x1, y1, z1);
    }

    private static (int X, int Y, int Z) PointKey(Point3d point) =>
        (GridCoordinate(point.X), GridCoordinate(point.Y), GridCoordinate(point.Z));

    private static int GridCoordinate(double value)
    {
        var integer = Math.Round(value);
        if (!(Math.Abs(value - integer) <= 1e-8))
            throw new InvalidOperationException($"Expected an integer fixture coordinate, observed {value}.");
        return (int)integer;
    }

    private sealed class SplitCounts
    {
        internal int Faces;
        internal int Edges;
        internal int Merges;
    }

    private sealed record Label(int Value, bool IsFace, SplitCounts Counts) : IBrepProvenance<Label>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 57;

        public Label Split(Label? child)
        {
            Interlocked.Increment(ref (IsFace ? ref Counts.Faces : ref Counts.Edges));
            return this with { Value = Value * 10 + (child?.Value ?? 0) };
        }

        public Label Merge(Label? survivor)
        {
            Interlocked.Increment(ref Counts.Merges);
            return this with { Value = (survivor?.Value ?? 0) * 100 + Value };
        }
        public Label Coincident(Label? survivor) => throw new InvalidOperationException("These selections require no coincidence callback.");
    }
}
