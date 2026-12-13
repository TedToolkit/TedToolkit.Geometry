using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SelectedBoxRoundTests
{
    private static readonly double[] Dimensions = [6, 8, 10];

    [Test]
    [Arguments("single", 2, 1, .75)]
    [Arguments("adjacent", 2, 3, 1.25)]
    [Arguments("opposite", 2, 5, 1.75)]
    [Arguments("four", 0, 15, 1.25)]
    [Arguments("wide", 1, 1, 4d)]
    public async Task Should_round_selected_parallel_edges_to_both_caps(string name, int axis, int corners, double radius)
    {
        var reference = await SolidCoreReference.ReadObservations("selected_box_rounds", "TEDTOOLKIT_SELECTED_BOX_ROUNDS_SOLIDCORE_REFERENCE");
        var frame = Frame3d.Identity;
        if (name is "opposite" or "adjacent")
            await Assert.That(Frame3d.TryCreate(new(-7, 2, 12), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateBox(frame, Dimensions[0], Dimensions[1], Dimensions[2]);
        if (name == "opposite")
            source = BrepConverter.ToKernel(Exchange(BrepConverter.ToRecord(source)), validateTopology: true);
        var sourceJson = JsonSerializer.Serialize(BrepConverter.ToRecord(source));

        var selections = new List<BrepEdgeId>();
        var u = (axis + 1) % 3;
        var v = (axis + 2) % 3;
        for (var i = 0; i < 4; i++)
        {
            if ((corners & (1 << i)) == 0)
                continue;
            var point = new double[3];
            point[axis] = Dimensions[axis] / 2;
            point[u] = i is 1 or 2 ? Dimensions[u] : 0;
            point[v] = i is 2 or 3 ? Dimensions[v] : 0;
            selections.Add(Pick(source, frame.ToWorld(new Point3d(point[0], point[1], point[2]))));
        }
        var roundedCount = selections.Count;
        selections.Add(selections[0]);
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, selections.ToArray(), radius, out var result)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(source))).IsEqualTo(sourceJson);
        var body = result!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord cylinder && cylinder.Radius == radius))
            .IsEqualTo(roundedCount);
        var expected = reference[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(expected[..4].SequenceEqual(counts)).IsTrue();
        await CheckRoundSeams(body, roundedCount);

        var section = Dimensions[u] * Dimensions[v] - roundedCount * radius * radius * (1 - Math.PI / 4);
        var perimeter = 2 * (Dimensions[u] + Dimensions[v]) - roundedCount * radius * (2 - Math.PI / 2);
        var area = 2 * section + Dimensions[axis] * perimeter;
        var volume = section * Dimensions[axis];
        var measured = BrepOperations.Measure(record, 1e-8);
        await Near(measured.SurfaceArea, area);
        await Near(measured.Volume, volume);
        await Near(measured.SurfaceArea, expected[7]);
        await Near(measured.Volume, expected[8]);
        var samples = reference[$"{name}-samples"];
        await Assert.That(samples.Length).IsEqualTo(3 * record.Faces.Length);
        for (var i = 0; i < samples.Length; i += 3)
        {
            var p = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var closest = body.ClosestPointTo(p, 1e-7);
            await Assert.That(closest.HasValue).IsTrue();
            await Near(closest!.Value.Distance, 0);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.005) { RefineSurfaceInterior = true });
        var meshed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = reference[$"{name}-mesh"];
        await Assert.That((meshed.OpenEdges, meshed.InvalidEdges, meshed.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(nativeMesh[2..5].SequenceEqual([meshed.OpenEdges, meshed.InvalidEdges, meshed.Euler])).IsTrue();
        await Near(meshed.Area, nativeMesh[5], .003);
        await Near(meshed.Volume, nativeMesh[6], .003);

        var read = Exchange(record);
        read.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(read, validateTopology: true).IsManifoldSolid).IsTrue();
        var exchanged = BrepOperations.Measure(read, 1e-8);
        await Near(exchanged.SurfaceArea, area);
        await Near(exchanged.Volume, volume);
    }

    [Test]
    public async Task Should_carry_surviving_attributes_and_remove_the_selected_edge()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var selected = Pick(source, new(0, 0, 5));
        var trimmed = Pick(source, new(3, 0, 0));
        var vertex = new BrepVertexId(Array.FindIndex(source.Vertices.ToArray(), value => value.Point == new Point3d(6, 8, 0)));
        source = source.WithFaceMassAttribute(new(0), new(11, 1))
            .WithEdgeMassAttribute(trimmed, new(22, .2)).WithEdgeMassAttribute(selected, new(99, 1))
            .WithVertexMassAttribute(vertex, new(33, .3));
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [selected], .75, out var body)).IsTrue();
        var face = body!.Faces.ToArray().Single(value => value.MassAttribute.HasValue);
        await Assert.That(face.MassAttribute!.Value.Density).IsEqualTo(11);
        var edge = body.Edges.ToArray().Single(value => value.MassAttribute.HasValue);
        await Assert.That(edge.MassAttribute!.Value.Density).IsEqualTo(22);
        await Near(edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min)).Length, 5.25);
        var kept = body.Vertices.ToArray().Single(value => value.MassAttribute.HasValue);
        await Assert.That(kept.Point).IsEqualTo(new Point3d(6, 8, 0));
        await Assert.That(kept.MassAttribute!.Value.Density).IsEqualTo(33);
    }

    [Test]
    [Arguments("turn")]
    [Arguments("tripod")]
    [Arguments("zigzag")]
    [Arguments("collar")]
    [Arguments("two-balls")]
    [Arguments("opposite-mitres")]
    public async Task Should_join_mixed_axis_rounds_through_mitres_and_ball_corners(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("mixed_box_rounds", "TEDTOOLKIT_MIXED_BOX_ROUNDS_SOLIDCORE_REFERENCE");
        const double radius = 1.25;
        (int Corner, int Axis)[] selected = name switch
        {
            "turn" => [(0, 0), (0, 1)],
            "tripod" => [(0, 0), (0, 1), (0, 2)],
            "zigzag" => [(0, 2), (4, 0), (5, 1)],
            "collar" => [(0, 0), (0, 1), (1, 1), (2, 0)],
            "two-balls" => [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2)],
            "opposite-mitres" => [(0, 0), (0, 1), (1, 2)],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var frame = Frame3d.Identity;
        if (name is "collar" or "two-balls")
            await Assert.That(Frame3d.TryCreate(new(2, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var size = name == "opposite-mitres" ? new[] { 2d, 8d, 10d } : Dimensions;
        var source = BrepPrimitives.CreateBox(frame, size[0], size[1], size[2]);
        var counts = new int[8];
        var edges = new List<BrepEdgeId>();
        var length = 0d;
        foreach (var (corner, axis) in selected)
        {
            var point = Enumerable.Range(0, 3).Select(i => size[i] * (i == axis ? .5 : (corner >> i) & 1)).ToArray();
            edges.Add(Pick(source, frame.ToWorld(new Point3d(point[0], point[1], point[2]))));
            length += size[axis];
            counts[corner]++;
            counts[corner | (1 << axis)]++;
        }
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, edges.ToArray(), radius, out var rounded)).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));

        var clips = counts.Count(count => count == 1);
        var mitres = counts.Count(count => count == 2);
        var balls = counts.Count(count => count == 3);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is BallPatchSurfaceRecord)).IsEqualTo(balls);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(selected.Length);
        await CheckRoundSeams(body, selected.Length, clips, mitres, balls);
        var cut = radius * radius * (1 - Math.PI / 4);
        var boxArea = 2 * (size[0] * size[1] + size[1] * size[2] + size[2] * size[0]);
        var area = boxArea + (Math.PI / 2 - 2) * radius * length - clips * cut + (mitres + balls) * radius * radius * (3 - Math.PI);
        var cube = radius * radius * radius;
        var volume = size[0] * size[1] * size[2] - cut * length + cube * (mitres * (5d / 3 - Math.PI / 2) + balls * (2 - 7 * Math.PI / 12));
        await CheckBodyAgainstReference(body, record, frame, name, reference, area, volume);
    }

    [Test]
    [Arguments("parallel")]
    [Arguments("parallel-wide")]
    [Arguments("isolated")]
    [Arguments("turn-and-rail")]
    [Arguments("ball-and-turn")]
    [Arguments("two-balls")]
    public async Task Should_apply_independent_radii_to_groups_of_selected_edges(string name)
    {
        var reference = await SolidCoreReference.ReadObservations("per_edge_box_rounds", "TEDTOOLKIT_PER_EDGE_BOX_ROUNDS_SOLIDCORE_REFERENCE");
        (int Corner, int Axis, double Radius)[] selected = name switch
        {
            "parallel" => [(0, 2, .6), (1, 2, 1.2), (2, 2, .9), (3, 2, 1.8)],
            "parallel-wide" => [(0, 2, 4.25), (1, 2, 1.2)],
            "isolated" => [(0, 0, .6), (4, 1, 1.4), (3, 2, .95)],
            "turn-and-rail" => [(0, 0, .9), (0, 1, .9), (3, 2, 1.6)],
            "ball-and-turn" => [(0, 0, 1.1), (0, 1, 1.1), (0, 2, 1.1), (3, 2, .65), (5, 1, .65)],
            "two-balls" => [(0, 0, 1.1), (0, 1, 1.1), (0, 2, 1.1), (3, 2, 1.45), (5, 1, 1.45), (6, 0, 1.45)],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var frame = Frame3d.Identity;
        if (name is "isolated" or "ball-and-turn" or "two-balls")
        {
            await Assert.That(Frame3d.TryCreate(new(2, -6, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            Array.Reverse(selected);
        }
        var source = BrepPrimitives.CreateBox(frame, 6, 8, 10);
        if (name == "two-balls")
            source = BrepConverter.ToKernel(Exchange(BrepConverter.ToRecord(source)), validateTopology: true);
        var counts = new int[8];
        var radii = new double[8];
        var edges = new List<BrepEdgeRound>();
        var area = 376d;
        var volume = 480d;
        foreach (var (corner, axis, radius) in selected)
        {
            var point = Enumerable.Range(0, 3).Select(i => Dimensions[i] * (i == axis ? .5 : (corner >> i) & 1)).ToArray();
            edges.Add(new(Pick(source, frame.ToWorld(new Point3d(point[0], point[1], point[2]))), radius));
            var other = corner | (1 << axis);
            counts[corner]++;
            counts[other]++;
            radii[corner] = radii[other] = radius;
            area += (Math.PI / 2 - 2) * radius * Dimensions[axis];
            volume -= radius * radius * (1 - Math.PI / 4) * Dimensions[axis];
        }
        for (var i = 0; i < counts.Length; i++)
        {
            var r = radii[i];
            area += r * r * (counts[i] == 1 ? Math.PI / 4 - 1 : 3 - Math.PI);
            volume += r * r * r * (counts[i] switch { 2 => 5d / 3 - Math.PI / 2, 3 => 2 - 7 * Math.PI / 12, _ => 0 });
        }
        edges.Add(edges[0]);
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, edges.ToArray(), out var rounded)).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        var cylinders = record.Faces.Select(face => face.SurfaceLabel).OfType<CylinderSurfaceRecord>().Select(wall => wall.Radius).Order();
        await Assert.That(cylinders.SequenceEqual(selected.Select(edge => edge.Radius).Order())).IsTrue();
        var balls = record.Faces.Select(face => face.SurfaceLabel).OfType<BallPatchSurfaceRecord>().Select(ball => ball.Radius).Order();
        await Assert.That(balls.SequenceEqual(radii.Where((_, index) => counts[index] == 3).Order())).IsTrue();
        await CheckRoundSeams(body, selected.Length, counts.Count(c => c == 1), counts.Count(c => c == 2), counts.Count(c => c == 3));
        await CheckBodyAgainstReference(body, record, frame, name, reference, area, volume);
    }

    [Test]
    public async Task Should_refuse_conflicting_radii_unequal_junctions_and_overlapping_trims()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var edge = Pick(source, new(0, 0, 5));
        var incident = Pick(source, new(3, 0, 0));
        var parallel = Pick(source, new(6, 0, 5));
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [new(edge, 1), new(incident, 1.25)], out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [new(edge, 4.25), new(parallel, 2)], out _)).IsFalse();
        await Assert.That(() => ExactRoundBuilder.TryRoundEdges(source, [new(edge, 1), new(edge, 2)], out _)).Throws<ArgumentException>();
        await Assert.That(() => ExactRoundBuilder.TryRoundEdges(source, [new(edge, double.NaN)], out _)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckBodyAgainstReference(Brep body, BrepRecord record, Frame3d frame, string name,
        IReadOnlyDictionary<string, double[]> reference, double area, double volume)
    {
        var native = reference[name];
        double[] topology = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(native[..4].SequenceEqual(topology)).IsTrue();
        var properties = BrepOperations.Measure(record, 1e-8);
        await Near(properties.SurfaceArea, area);
        await Near(properties.Volume, volume);
        await Near(properties.SurfaceArea, native[7]);
        await Near(properties.Volume, native[8]);

        var samples = reference[$"{name}-samples"];
        await Assert.That(samples.Length).IsEqualTo(3 * record.Faces.Length);
        for (var i = 0; i < samples.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var closest = body.ClosestPointTo(point, 1e-7);
            await Assert.That(closest.HasValue).IsTrue();
            await Near(closest!.Value.Distance, 0);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.005) { RefineSurfaceInterior = true });
        var measuredMesh = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = reference[$"{name}-mesh"];
        await Assert.That((measuredMesh.OpenEdges, measuredMesh.InvalidEdges, measuredMesh.Euler)).IsEqualTo((0, 0, 2));
        await Near(measuredMesh.Area, nativeMesh[5], .003);
        await Near(measuredMesh.Volume, nativeMesh[6], .003);

        var restored = Exchange(record);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var reopened = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        if (name == "collar")
        {
            // The pinned STEP reader with SmlibImportTrims accepts the collar and its Full geometry check.
            var validation = reopened.CheckBrep(BrepValidationLevel.Full);
            await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        }
        var exchanged = BrepOperations.Measure(restored, 1e-8);
        await Near(exchanged.SurfaceArea, area);
        await Near(exchanged.Volume, volume);
    }

    [Test]
    public async Task Should_read_fixed_rational_trims_on_the_opposite_box_mitres()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 8, 10);
        BrepEdgeId[] selected = [Pick(stock, new(1, 0, 0)), Pick(stock, new(0, 4, 0)), Pick(stock, new(2, 0, 5))];
        await Assert.That(ExactRoundBuilder.TryRoundEdges(stock, selected, 1.25, out var rounded)).IsTrue();
        var record = Exchange(BrepConverter.ToRecord(rounded!));
        // The same STEP part's pinned SmlibImportTrims record keeps its 1e-6 mm working allowance.
        await Assert.That(record.Tolerance!.Value).IsEqualTo(1e-6);
        await Assert.That(record.Edges.All(edge => edge.Tolerance == 1e-6)).IsTrue();
        await Assert.That(record.Vertices.All(vertex => vertex.Tolerance == 1e-6)).IsTrue();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        // SmlibImportTrims writes the four uses of STEP edges #174 and #792 as single rational quartics.
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        var edges = Enumerable.Range(0, record.Edges.Length).Where(index => IsMitre(record.Edges[index])).ToHashSet();
        await Assert.That(edges.Count).IsEqualTo(2);
        var trims = record.Faces.Where(face => face.SurfaceLabel is CylinderSurfaceRecord).SelectMany(face => face.Loops)
            .SelectMany(loop => record.Loops[loop].Trims).Where(trim => trim.Edge is int edge && edges.Contains(edge)).ToArray();
        await Assert.That(trims.Length).IsEqualTo(4);

        double[] expectedWeights = [1, 0.8535533905932738, 0.804737854124365, 0.8535533905932738, 1];
        foreach (var trim in trims)
        {
            await Assert.That(trim.ParameterCurve is HomogeneousSplineCurve2dRecord).IsTrue();
            var spline = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
            await Assert.That(spline.Degree).IsEqualTo(4);
            await Assert.That(spline.Knots.SequenceEqual(new double[] { 0, 0, 0, 0, 0, 1, 1, 1, 1, 1 })).IsTrue();
            await Assert.That(spline.Controls.Length).IsEqualTo(expectedWeights.Length);
            for (var i = 0; i < expectedWeights.Length; i++)
                await Assert.That(spline.Controls[i].Weight).IsEqualTo(expectedWeights[i]).Within(2e-15);
        }

        bool IsMitre(EdgeRecord edge)
        {
            if (edge.StartVertex is not int first || edge.EndVertex is not int last)
                return false;
            var a = record.Vertices[first].Point;
            var b = record.Vertices[last].Point;
            return IsPair(new(.75, 0, 1.25), new(2, 1.25, 0)) || IsPair(new(1.25, 1.25, 0), new(0, 0, 1.25));

            bool IsPair(Coordinate3 start, Coordinate3 end) => a == start && b == end || a == end && b == start;
        }
    }

    [Test]
    public async Task Should_close_and_orient_every_nonempty_box_edge_selection_with_sufficient_clearance()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var edges = new BrepEdgeId[12];
        var failedSelection = 0;
        for (var mask = 1; mask < 1 << 12; mask++)
        {
            var count = 0;
            for (var i = 0; i < edges.Length; i++)
                if ((mask & (1 << i)) != 0)
                    edges[count++] = new(i);
            if (!ExactRoundBuilder.TryRoundEdges(source, edges.AsSpan(0, count), .5, out var body) ||
                body.Vertices.Length - body.Edges.Length + body.Faces.Length != 2 || !EdgesHaveTwoOppositeUses(body))
            {
                failedSelection = mask;
                break;
            }
        }
        await Assert.That(failedSelection).IsEqualTo(0).Because("each of the 4095 selections must have two opposite trims along every edge");

        static bool EdgesHaveTwoOppositeUses(Brep body)
        {
            Span<int> forward = stackalloc int[body.Edges.Length];
            Span<int> reverse = stackalloc int[body.Edges.Length];
            forward.Clear();
            reverse.Clear();
            foreach (var loop in body.Loops)
            foreach (var use in loop.Edges)
            {
                if (use.IsReversed)
                    reverse[use.Edge.Index]++;
                else
                    forward[use.Edge.Index]++;
            }
            return forward.IndexOfAnyExcept(1) < 0 && reverse.IndexOfAnyExcept(1) < 0;
        }
    }

    [Test]
    public async Task Should_route_a_selection_of_every_box_edge_to_the_spherical_corner_construction()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var edges = Enumerable.Range(0, source.Edges.Length).Reverse().Select(index => new BrepEdgeId(index)).ToArray();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, edges, 1.25, out var body)).IsTrue();
        var record = BrepConverter.ToRecord(body!);
        var expected = BrepOperations.Measure(BrepConverter.ToRecord(BrepPrimitives.CreateRoundedBox(Frame3d.Identity, 6, 8, 10, 1.25)));
        var measured = BrepOperations.Measure(record);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is BallPatchSurfaceRecord)).IsEqualTo(8);
        await Near(measured.SurfaceArea, expected.SurfaceArea);
        await Near(measured.Volume, expected.Volume);
    }

    [Test]
    public async Task Should_decline_overlapping_rounds_and_nonrectangular_solids()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 8, 10);
        var first = Pick(source, new(0, 0, 5));
        var axial = Pick(source, new(3, 0, 0));
        var parallel = Pick(source, new(6, 0, 5));
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [], 1, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [first, axial], 6, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [first, parallel], 3, out _)).IsFalse();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(source, [first], 7, out _)).IsFalse();
        await Assert.That(() => ExactRoundBuilder.TryRoundEdges(source, [new(-1)], 1, out _)).Throws<ArgumentOutOfRangeException>();
        Point3d[] points = [default, new(6, 0, 0), new(7, 8, 0), new(1, 8, 0)];
        var profile = Enumerable.Range(0, 4).Select(i => new LineSegment3d(points[i], points[(i + 1) % 4]).ToBSplineCurve()).ToArray();
        var skew = BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 10);
        await Assert.That(skew.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryRoundEdges(skew, [Pick(skew, new(0, 0, 5))], 1, out _)).IsFalse();
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Array.FindIndex(body.Edges.ToArray(), edge =>
        edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(point).Length < 1e-7));

    private static BrepRecord Exchange(BrepRecord record)
    {
        var file = StepPartWriter.Write([new(record)], partName: "selected-box-rounds");
        var step = StepPart21.Parse(file.Text);
        var representation = step.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        return new StepGeometryReader(step, context).ReadSolid(file.Bodies.Single().Solids.Single());
    }

    private static Task CheckRoundSeams(Brep body, int roundedCount) =>
        CheckRoundSeams(body, roundedCount, clips: 2 * roundedCount, mitres: 0, balls: 0);

    private static async Task CheckRoundSeams(Brep body, int roundedCount, int clips, int mitres, int balls)
    {
        var uses = new List<(BrepFace Face, BrepEdgeUse Use)>[body.Edges.Length];
        for (var i = 0; i < uses.Length; i++)
            uses[i] = [];
        foreach (var face in body.Faces.ToArray())
        foreach (var use in body.Loops[face.Loops[0].Index].Edges.ToArray())
            uses[use.Edge.Index].Add((face, use));

        var smooth = 0;
        var cut = 0;
        var mitreEdges = 0;
        var ballEdges = 0;
        foreach (var pair in uses)
        {
            await Assert.That(pair.Count).IsEqualTo(2);
            var (a, b) = (pair[0], pair[1]);
            await Assert.That(a.Use.IsReversed).IsNotEqualTo(b.Use.IsReversed);
            var edge = body.Edges[a.Use.Edge.Index];
            var cylinders = (a.Face.SurfaceLabel is CylinderFaceLabel ? 1 : 0) + (b.Face.SurfaceLabel is CylinderFaceLabel ? 1 : 0);
            var adjacentBall = a.Face.SurfaceLabel is BallPatchLabel || b.Face.SurfaceLabel is BallPatchLabel;
            var straight = edge.Curve is LineSegment3d or Line3d or BSplineCurve { Degree: 1 };
            if (cylinders == 2)
                mitreEdges++;
            else if (adjacentBall)
                ballEdges++;
            else if (cylinders == 1 && straight)
                smooth++;
            else if (cylinders == 1)
                cut++;
            foreach (var fraction in new[] { .24, .65 })
            {
                var p = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                var n0 = await Lift(a, fraction, p);
                var n1 = await Lift(b, fraction, p);
                if (cylinders == 1)
                    await Near(n0.Dot(n1), straight || adjacentBall ? 1 : 0);
                if (cylinders == 2)
                    await Assert.That(n0.Dot(n1)).IsLessThan(1);
            }
        }
        await Assert.That((smooth, cut, mitreEdges, ballEdges)).IsEqualTo((2 * roundedCount, clips, mitres, 3 * balls));

        static async Task<Vector3d> Lift((BrepFace Face, BrepEdgeUse Use) face, double fraction, Point3d expected)
        {
            var uv = face.Use.ParameterCurve.Evaluate(fraction);
            var surface = face.Face.Surface;
            var s = Math.Clamp(uv.X, surface.DomainU.Start, surface.DomainU.End);
            var t = Math.Clamp(uv.Y, surface.DomainV.Start, surface.DomainV.End);
            await Near(uv.X, s, 1e-13);
            await Near(uv.Y, t, 1e-13);
            var (point, u, v) = surface.EvaluateWithDerivatives(s, t);
            await Near(point.OffsetFrom(expected).Length, 0);
            await Assert.That(u.Cross(v).TryNormalizeDirection(out var normal)).IsTrue();
            return normal;
        }
    }

    private static async Task Near(double actual, double expected, double relative = 1e-7) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(relative * Math.Max(1, Math.Abs(expected)));
}
