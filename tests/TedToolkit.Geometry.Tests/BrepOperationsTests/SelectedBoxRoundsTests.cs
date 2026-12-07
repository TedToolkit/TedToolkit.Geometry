using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedBoxRoundsTests
{
    /// <summary>Checks the pinned narrow box, including overlap and face IDs in either selection order.</summary>
    [Test]
    [Arguments(.5, false, true)]
    [Arguments(.5, true, true)]
    [Arguments(1.5, false, false)]
    public async Task Should_round_the_narrow_box_only_while_its_shared_support_fits(double radius, bool reverse, bool fits)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var original = JsonSerializer.Serialize(source);
        var front = Pick(box, new(5, 0, 10));
        var back = Pick(box, new(5, 2, 10));
        BrepEdgeRound[] selection = reverse ? [new(back, radius), new(front, radius)] : [new(front, radius), new(back, radius)];

        var success = BrepOperations.TryRoundSelectedBoxEdges(source, selection, out var result, out var faces);

        await Assert.That(success).IsEqualTo(fits);
        if (!fits)
        {
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            await Assert.That(BrepOperations.TryRoundBoxEdge(source, front, radius, out _, out _)).IsTrue();
        }
        else
        {
            var rounded = result!;
            await CheckClosedRecord(rounded);
            await Assert.That((rounded.Vertices.Length, rounded.Edges.Length, rounded.Faces.Length)).IsEqualTo((12, 18, 8));
            await Assert.That(faces.Length).IsEqualTo(2);
            var frontAxis = new Point3d(5, radius, 10 - radius);
            var backAxis = new Point3d(5, 2 - radius, 10 - radius);
            await CheckCylinder(rounded, faces[0], radius, new(1, 0, 0), reverse ? backAxis : frontAxis);
            await CheckCylinder(rounded, faces[1], radius, new(1, 0, 0), reverse ? frontAxis : backAxis);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Distinguishes the two quarter-cylinder patches even when they share an axis, radius, and support.</summary>
    [Test]
    public async Task Should_match_opposite_corners_on_the_same_cylinder_to_their_selected_edges()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 10);
        BrepEdgeRound[] rounds = [new(Pick(box, new(2, 2, 5)), 1), new(Pick(box, new(0, 0, 5)), 1)];

        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(BrepConverter.ToRecord(box), rounds, out var result,
            out var faces)).IsTrue();

        var rounded = result!;
        var body = await CheckClosedRecord(rounded);
        await Assert.That(faces.Length).IsEqualTo(2);
        await Assert.That(faces[0]).IsNotEqualTo(faces[1]);
        var diagonal = 1 / Math.Sqrt(2);
        for (var i = 0; i < faces.Length; i++)
        {
            await CheckCylinder(rounded, faces[i], 1, new(0, 0, 1), new(1, 1, 5));
            var surface = body.GetFace(faces[i]).Surface;
            var uv = surface.ActiveSurfaceBounds.Midpoint;
            var onPatch = surface.Evaluate(uv.X, uv.Y);
            var coordinate = 1 + (i == 0 ? diagonal : -diagonal);
            await Assert.That(onPatch.X).IsEqualTo(coordinate).Within(1e-8);
            await Assert.That(onPatch.Y).IsEqualTo(coordinate).Within(1e-8);
        }
    }

    /// <summary>Checks the topology and measures of historical native FilletSession parallel-edge captures.</summary>
    [Test]
    [Arguments("adjacent")]
    [Arguments("parallel")]
    [Arguments("parallel-wide")]
    public async Task Should_match_the_archived_parallel_round_geometry(string name)
    {
        var commonRadius = name == "adjacent";
        var archived = commonRadius
            ? await SolidCoreReference.ReadObservations("selected_box_rounds", "TEDTOOLKIT_SELECTED_BOX_ROUNDS_SOLIDCORE_REFERENCE")
            : await SolidCoreReference.ReadObservations("per_edge_box_rounds", "TEDTOOLKIT_PER_EDGE_BOX_ROUNDS_SOLIDCORE_REFERENCE");
        double[] radii = name switch
        {
            "adjacent" => [1.25, 1.25],
            "parallel" => [.6, 1.2, .9, 1.8],
            "parallel-wide" => [4.25, 1.2],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var frame = Frame3d.Identity;
        if (commonRadius)
            await Assert.That(Frame3d.TryCreate(new(-7, 2, 12), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var box = BrepPrimitives.CreateBox(frame, 6, 8, 10);
        var source = BrepConverter.ToRecord(box);
        var original = JsonSerializer.Serialize(source);
        var selection = new BrepEdgeRound[radii.Length];
        for (var i = 0; i < radii.Length; i++)
        {
            var edge = Pick(box, frame.ToWorld(new Point3d((i & 1) == 0 ? 0 : 6, (i & 2) == 0 ? 0 : 8, 5)));
            selection[i] = new(edge, radii[i]);
        }

        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(source, selection, out var result, out var faces)).IsTrue();

        var rounded = result!;
        await CheckClosedRecord(rounded);
        await Assert.That(faces.Length).IsEqualTo(selection.Length);
        for (var i = 0; i < faces.Length; i++)
        {
            var radius = radii[i];
            var axisPoint = frame.ToWorld(new Point3d((i & 1) == 0 ? radius : 6 - radius, (i & 2) == 0 ? radius : 8 - radius, 5));
            await CheckCylinder(rounded, faces[i], radius, frame.ZAxis, axisPoint);
        }

        var expected = archived[name];
        double[] topology = [rounded.Vertices.Length, rounded.Edges.Length, rounded.Faces.Length, rounded.Regions.Length];
        await Assert.That(topology.SequenceEqual(expected[..4])).IsTrue();
        var section = 6 * 8 - (1 - Math.PI / 4) * radii.Sum(radius => radius * radius);
        var perimeter = 2 * (6 + 8) - (2 - Math.PI / 2) * radii.Sum();
        var measured = BrepOperations.Measure(rounded, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[7]).Within(1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(2 * section + 10 * perimeter).Within(1e-7);
        await Assert.That(measured.Volume).IsEqualTo(expected[8]).Within(1e-7);
        await Assert.That(measured.Volume).IsEqualTo(10 * section).Within(1e-7);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Refuses ambiguous repeated picks and selections outside the parallel batch.</summary>
    [Test]
    [Arguments("duplicate")]
    [Arguments("mixed")]
    [Arguments("single")]
    public async Task Should_refuse_selections_outside_the_parallel_batch(string kind)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var front = new BrepEdgeRound(Pick(box, new(5, 0, 10)), .5);
        BrepEdgeRound[] selection = kind switch
        {
            "duplicate" => [front, front],
            "mixed" => [front, new(Pick(box, new(0, 1, 10)), .5)],
            "single" => [front],
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };

        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(source, selection, out var result, out var faces)).IsFalse();

        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
    }

    /// <summary>Refuses a selected line carried by a spline form on an otherwise admissible narrow box.</summary>
    [Test]
    public async Task Should_refuse_a_selected_edge_with_an_analytic_spline_form()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var front = Pick(box, new(5, 0, 10));
        var back = Pick(box, new(5, 2, 10));
        BrepEdgeRound[] selection = [new(front, .5), new(back, .5)];
        var formedEdge = BrepConverter.WithAnalyticEdgeForm(source.Edges[front.Index]);
        var withForm = source with { Edges = source.Edges.SetItem(front.Index, formedEdge) };

        withForm.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(source, selection, out _, out _)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedBoxEdges(withForm, selection, out var result, out var faces)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
    }

    /// <summary>Rejects a UV trim interval that only partially traverses the spatial edge.</summary>
    [Test]
    public async Task Should_reject_a_trim_interval_that_does_not_match_its_edge()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var loop = source.Loops[0];
        var trim = loop.Trims[0] with { ParameterInterval = new(.1, .9) };
        var mismatched = source with { Loops = source.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, trim) }) };
        BrepEdgeRound[] selection = [new(Pick(box, new(5, 0, 10)), .5), new(Pick(box, new(5, 2, 10)), .5)];

        mismatched.ValidateTopology();
        await Assert.That(() => BrepOperations.TryRoundSelectedBoxEdges(mismatched, selection, out _, out _))
            .Throws<ArgumentException>();
    }

    private static async Task<Brep> CheckClosedRecord(BrepRecord rounded)
    {
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(rounded.Edges.All(edge => edge.Uses is { } uses && uses.Length == 2)).IsTrue();
        var body = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        return body;
    }

    private static async Task CheckCylinder(BrepRecord record, BrepFaceId face, double radius, Vector3d axis, Point3d axisPoint)
    {
        var cylinder = (CylinderSurfaceRecord)record.Faces[face.Index].SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(radius);
        var frame = FrameConverter.ToKernel(cylinder.Frame);
        await Assert.That(frame.ZAxis.Cross(axis).Length).IsLessThan(1e-9);
        await Assert.That(axisPoint.OffsetFrom(frame.Origin).Cross(frame.ZAxis).Length).IsLessThan(1e-9);
    }

    private static BrepEdgeId Pick(Brep body, Point3d midpoint)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length <= 1e-9)
                return new(i);
        }
        throw new InvalidOperationException("The box edge is missing.");
    }
}
