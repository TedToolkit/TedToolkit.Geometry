using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepBooleanCompositionTests
{
    [Test]
    public async Task Should_match_the_native_postfix_forest_including_absent_and_unused_inputs()
    {
        var bodies = new[] { Box(0, 2), Box(1, 2), Box(0, 3), Box(10, 2), Box(11, 2), Box(20, 1) };
        var records = Array.ConvertAll(bodies, body => BrepConverter.ToRecordWithRadialUses(body));
        BrepBooleanToken[] tokens = [BrepBooleanToken.Operand(2), BrepBooleanToken.Operand(1),
            BrepBooleanToken.Operator(BrepBooleanOperation.Difference), BrepBooleanToken.Operand(0),
            BrepBooleanToken.Operand(3), BrepBooleanToken.Operand(4), BrepBooleanToken.Operator(BrepBooleanOperation.Intersection),
            BrepBooleanToken.Operand(2)];
        var native = (await CurvatureSampleReference.Read())["boolean-postfix-forest"];
        var output = BrepOperations.EvaluateBooleanForest(records, tokens);
        await Assert.That(output.Length).IsEqualTo((int)native[0]);
        for (var i = 0; i < output.Length; i++)
        {
            var body = output[i] is { } record ? BrepConverter.ToKernel(record, validateTopology: true) : null;
            await CheckSolid(body, native.AsSpan(1 + 7 * i, 7).ToArray());
        }
        await Assert.That(BrepConverter.ToKernel(records[2]).GetVolume()).IsEqualTo(36d).Within(1e-9);
        await Assert.That(ReferenceEquals(Brep.EvaluateBooleanForest(bodies, tokens)[^1], bodies[^1])).IsTrue();
    }

    [Test]
    public async Task Should_preserve_the_native_direction_of_a_reverse_difference_fold()
    {
        var records = Array.ConvertAll(new[] { Box(0, 1), Box(1, 1), Box(0, 3) }, body => BrepConverter.ToRecord(body));
        var result = BrepConverter.ToKernel(BrepOperations.FoldBoolean(records, BrepBooleanOperation.Difference), validateTopology: true);
        await CheckSolid(result, (await CurvatureSampleReference.Read())["boolean-reverse-fold"]);
        await Assert.That(() => BrepOperations.FoldBoolean([records[0], records[0]], BrepBooleanOperation.Union))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_validate_postfix_references_and_binary_stack_entries()
    {
        var body = Box(0, 2);
        var union = BrepBooleanToken.Operator(BrepBooleanOperation.Union);
        await Assert.That(() => Brep.EvaluateBooleanForest([body], [BrepBooleanToken.Operand(1)])).Throws<ArgumentException>();
        foreach (var depth in new[] { 0, 1 })
        {
            BrepBooleanToken[] tokens = depth == 0 ? [union] : [BrepBooleanToken.Operand(0), union, BrepBooleanToken.Operand(100)];
            var arity = await Assert.That(() => Brep.EvaluateBooleanForest([body], tokens)).Throws<BrepBooleanTreeArityException>();
            await Assert.That(arity!.Available).IsEqualTo(depth);
            await Assert.That(arity.ParamName).IsEqualTo("tokens");
        }
        var missing = await Assert.That(() => Brep.EvaluateBooleanForest([body, null],
            [BrepBooleanToken.Operand(0), BrepBooleanToken.Operand(1), union])).Throws<ArgumentException>();
        await Assert.That(missing!.GetType()).IsEqualTo(typeof(ArgumentException));
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        await Assert.That(() => Brep.EvaluateBooleanForest([body], [], canceled.Token)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_match_the_native_planar_sheet_list_operations()
    {
        var native = await CurvatureSampleReference.Read();
        var spans = native["boolean-planar-sheet-lists"];
        var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var second = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(.5, 0, 0)), 1, 1);
        var offset = 0;
        foreach (var (a, b, operation) in new[]
        {
            (first, second, PlanarBooleanOperation.Intersection), (first, second, PlanarBooleanOperation.Union),
            (first, second, PlanarBooleanOperation.ExclusiveOr), (first, second, PlanarBooleanOperation.Difference),
            (second, first, PlanarBooleanOperation.Difference),
        })
        {
            var result = PlanarThroughRecord(a, b, operation);
            var count = (int)spans[offset++];
            await Assert.That(result.Faces.Length).IsEqualTo(count);
            var faceBounds = Enumerable.Range(0, count).Select(i => result.GetFaceBounds(new(i), BrepBoundsMode.Tight))
                .OrderBy(bounds => bounds.Min.X).ToArray();
            var area = 0d;
            foreach (var bounds in faceBounds)
            {
                var x0 = spans[offset++];
                var x1 = spans[offset++];
                await SurfaceControlNetEditTests.CheckValues([bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z],
                    [x0, 0, 0, x1, 1, 0], 1e-9);
                area += x1 - x0;
            }
            await Assert.That(result.GetSurfaceArea()).IsEqualTo(area).Within(1e-9);
            CheckFull(result, operation.ToString());
        }
        await Assert.That(offset).IsEqualTo(spans.Length);
        await Assert.That(native["boolean-planar-sheet-rejects-separated-planes"][0]).IsEqualTo(1d);
        var tiltedAway = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(0, 0, 1)), 1, 1);
        await Assert.That(() => PlanarThroughRecord(first, tiltedAway, PlanarBooleanOperation.Union)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_preserve_the_native_planar_merge_partitions_and_primary_shared_edge()
    {
        var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var second = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(.5, 0, 0)), 1, 1);
        var result = PlanarThroughRecord(first, second, PlanarBooleanOperation.Merge);
        var native = (await CurvatureSampleReference.Read())["boolean-planar-merge-partitions"];
        var areas = Enumerable.Range(0, result.Faces.Length).Select(i => result.GetFaceArea(new(i))).Order();
        var measurements = new List<double> { result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Shells.Length };
        measurements.AddRange(areas);
        for (var i = 0; i < result.Edges.Length; i++)
        {
            if (result.GetRadialEdgeUses(new(i)).Length != 2)
                continue;
            var edge = result.GetEdge(new(i));
            var from = result.GetVertex(edge.StartVertex!.Value).Point;
            var to = result.GetVertex(edge.EndVertex!.Value).Point;
            measurements.AddRange([from.X, to.X, Math.Min(from.Y, to.Y), Math.Max(from.Y, to.Y)]);
        }
        await SurfaceControlNetEditTests.CheckValues(measurements.ToArray(), native, 1e-9);
        CheckFull(result, "partitioned merge");
    }

    [Test]
    public async Task Should_keep_holes_and_separate_point_contacts_in_composable_planar_results()
    {
        var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 4);
        var inset = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(1, 1, 0)), 2, 2);
        var touch = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(4, 4, 0)), 1, 1);
        var ring = PlanarThroughRecord(first, inset, PlanarBooleanOperation.Difference);
        await Assert.That(ring.GetFace(new(0)).Loops.Length).IsEqualTo(2);
        await Assert.That(ring.GetSurfaceArea()).IsEqualTo(12d).Within(1e-9);
        CheckFull(ring, "ring");
        var empty = PlanarThroughRecord(ring, inset, PlanarBooleanOperation.Intersection);
        await Assert.That(empty.Faces.IsEmpty).IsTrue();
        var pair = PlanarThroughRecord(ring, touch, PlanarBooleanOperation.Union);
        await Assert.That(pair.Faces.Length).IsEqualTo(2);
        await Assert.That(pair.GetSurfaceArea()).IsEqualTo(13d).Within(1e-9);
        CheckFull(pair, "point contact");
        var joined = PlanarThroughRecord(pair, inset, PlanarBooleanOperation.Union);
        await Assert.That(joined.Faces.Length).IsEqualTo(2);
        await Assert.That(joined.GetSurfaceArea()).IsEqualTo(17d).Within(1e-9);
        CheckFull(joined, "filled ring");
    }

    private static Brep Box(double x, double width) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, 0, 0)), width, 3, 4);

    private static Brep PlanarThroughRecord(Brep a, Brep b, PlanarBooleanOperation operation) => BrepConverter.ToKernel(
        BrepOperations.BooleanPlanar(BrepConverter.ToRecordWithRadialUses(a), BrepConverter.ToRecordWithRadialUses(b), operation),
        validateTopology: true);

    private static async Task CheckSolid(Brep? body, double[] native)
    {
        if (native[0] == 0)
        {
            await Assert.That(body).IsNull();
            return;
        }
        if (body is null)
            throw new InvalidOperationException("The native output slot contains a solid.");
        var bounds = body.GetBounds(BrepBoundsMode.Tight);
        await SurfaceControlNetEditTests.CheckValues([1, body.GetVolume(), bounds.Min.X, bounds.Max.X, body.Faces.Length,
            body.Edges.Length, body.Vertices.Length], native, 1e-8);
        CheckFull(body, "solid");
    }

    private static void CheckFull(Brep body, string label)
    {
        var check = body.CheckBrep(BrepValidationLevel.Full);
        if (!check.IsValid)
            throw new InvalidOperationException($"Invalid {label}. {string.Join(", ", check.Findings)}.");
    }
}
