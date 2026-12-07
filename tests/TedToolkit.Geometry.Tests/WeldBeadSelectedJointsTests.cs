using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadSelectedJointsTests
{
    /// <summary>Groups detached opposite welds by source body while keeping each face selection and the input records.</summary>
    [Test]
    public async Task Should_group_selected_joints_in_source_order_and_keep_each_ordered_face_pair()
    {
        // The source geometry and closed-form bead measures come from solidcore-ops/tests/bead.rs.
        var a = Part(0);
        var b = Part(200);
        var bodies = new[] { BrepConverter.ToRecord(a), BrepConverter.ToRecord(Part(400)), BrepConverter.ToRecord(b) };
        var before = JsonSerializer.Serialize(bodies);
        var left = Select(a, 0, 45, 4, 8, floorFirst: true);
        var right = Select(a, 0, 55, 4, 8, floorFirst: false);
        var other = Select(b, 2, 255, 6, 6);
        var joints = JsonSerializer.Deserialize<WeldBeadJointRecord[]>(JsonSerializer.Serialize(new[] { other, right, left }))!;

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints(bodies, joints, 0,
            out var records, out var failure)).IsTrue().Because(failure.ToString());
        await Assert.That(records.Length).IsEqualTo(2);
        var first = Read(records[0]);
        var last = Read(records[1]);
        await CheckSolid(first, 2, 3200);
        await CheckSolid(last, 1, 1800);
        var firstBounds = first.GetBounds(modelTolerance: 0);
        var lastBounds = last.GetBounds(modelTolerance: 0);
        await Assert.That(firstBounds.Min.X).IsEqualTo(41d).Within(1e-9);
        await Assert.That(firstBounds.Max.X).IsEqualTo(63d).Within(1e-9);
        await Assert.That(firstBounds.Max.Z).IsEqualTo(18d).Within(1e-9);
        await Assert.That(lastBounds.Min.X).IsEqualTo(255d).Within(1e-9);
        await Assert.That(lastBounds.Max.X).IsEqualTo(261d).Within(1e-9);
        var labelledFaces = Enumerable.Range(0, records[0].Faces.Length)
            .Where(index => records[0].Faces[index].SurfaceLabel is ExactRoundSurfaceRecord).ToArray();
        await Assert.That(labelledFaces.Length).IsEqualTo(2);
        await Assert.That(first.GetFaceBounds(new(labelledFaces[0]), modelTolerance: 0).Min.X)
            .IsEqualTo(55d).Within(1e-9);
        await Assert.That(JsonSerializer.Serialize(bodies)).IsEqualTo(before);
    }

    /// <summary>Returns the narrowest sagitta fit in one body or across bodies and publishes no partial result.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_return_the_smallest_sagitta_fit(bool acrossBodies)
    {
        var a = Part(0);
        var b = Part(200);
        var bodies = new[] { BrepConverter.ToRecord(a), BrepConverter.ToRecord(b) };
        var before = JsonSerializer.Serialize(bodies);
        var wide = Select(a, 0, 45, 6, 6);
        var narrow = acrossBodies ? Select(b, 1, 245, 4, 8) : Select(a, 0, 55, 4, 8);
        var joints = new[] { wide, narrow };

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints(bodies, joints, -5,
            out var denied, out var failure)).IsFalse();
        await Assert.That(denied).IsEmpty();
        await Assert.That(failure.BodyIndex).IsEqualTo(narrow.BodyIndex);
        await Assert.That(failure.JointIndex).IsEqualTo(1);
        var fit = failure.JointFailure.Construction.SectionFailure.SuggestedMagnitude.GetValueOrDefault();
        // For orthogonal legs 4 and 8, half of the chord times tan(atan(4 / 8) / 2) is 10 - 4 sqrt(5).
        await Assert.That(fit).IsEqualTo(10 - 4 * Math.Sqrt(5)).Within(1e-12);
        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints(bodies, joints, -.5 * fit,
            out var retried, out var retryFailure)).IsTrue().Because(retryFailure.ToString());
        await Assert.That(retried.Length).IsEqualTo(acrossBodies ? 2 : 1);
        await Assert.That(Read(retried[0]).GetMaterialCensus()).IsEqualTo((acrossBodies ? 1 : 2, 0));
        await Assert.That(JsonSerializer.Serialize(bodies)).IsEqualTo(before);
    }

    /// <summary>Keeps a later toe refusal visible when an earlier joint has already refused the sagitta.</summary>
    [Test]
    public async Task Should_preserve_the_limiting_face_when_a_later_joint_leg_fails()
    {
        var a = Part(0);
        var b = Part(200);
        var left = Select(a, 0, 45, 6, 6);
        var other = Select(b, 1, 255, 60, 6, floorFirst: true);
        var bodies = new[] { BrepConverter.ToRecord(a), BrepConverter.ToRecord(b) };
        var before = JsonSerializer.Serialize(bodies);

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints(bodies, [left, other], -5,
            out var records, out var failure)).IsFalse();
        await Assert.That(records).IsEmpty();
        await Assert.That(failure.BodyIndex).IsEqualTo(1);
        await Assert.That(failure.JointIndex).IsEqualTo(1);
        await Assert.That(failure.JointFailure.Reason).IsEqualTo(BrepPlanarWeldRefusal.LegPastFace);
        await Assert.That(failure.JointFailure.Face.GetValueOrDefault().Index).IsEqualTo(other.FirstSupport.GetValueOrDefault());
        await Assert.That(failure.JointFailure.SuggestedLeg.GetValueOrDefault()).IsEqualTo(45d).Within(3e-4);
        await Assert.That(JsonSerializer.Serialize(bodies)).IsEqualTo(before);
    }

    /// <summary>Refuses detached weld merging when two otherwise admissible beads overlap inside a channel.</summary>
    [Test]
    public async Task Should_refuse_overlapping_detached_welds()
    {
        var body = Part(0, channel: true);
        var left = Select(body, 0, 45, 6, 6);
        var right = Select(body, 0, 55, 6, 6);
        var record = BrepConverter.ToRecord(body);
        foreach (var joint in new[] { left, right })
        {
            await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints([record], [joint], 0,
                out var alone, out var singleFailure)).IsTrue().Because(singleFailure.ToString());
            await CheckSolid(Read(alone.Single()), 1, 1800);
        }

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints([record], [left, right], 0,
            out var records, out var failure)).IsFalse();
        await Assert.That(records).IsEmpty();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadJointBatchRefusal.UnprovedSeparation);
    }

    /// <summary>Applies both weld tolerances when a finite model coordinate equals a legacy interval sentinel.</summary>
    [Test]
    public async Task Should_pad_a_finite_sentinel_coordinate_before_proving_separation()
    {
        const double sentinel = 1111.111;
        const double offset = sentinel - 50;
        const double gap = 1.5 * Brep.DefaultTolerance;
        var body = Part(offset, channel: true);
        var record = BrepConverter.ToRecord(body);
        var left = Select(body, 0, offset + 45, 5, 6, floorFirst: true);
        var right = Select(body, 0, offset + 55, 5 - gap, 6, floorFirst: true);

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints([record], [left], 0,
            out var leftOutput, out var leftFailure)).IsTrue().Because(leftFailure.ToString());
        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints([record], [right], 0,
            out var rightOutput, out var rightFailure)).IsTrue().Because(rightFailure.ToString());
        var leftBody = Read(leftOutput.Single());
        var rightBody = Read(rightOutput.Single());
        var leftMax = leftBody.Faces.ToArray().Max(face => face.Surface.GetControlNetBounds().Max.X);
        var rightMin = rightBody.Faces.ToArray().Min(face => face.Surface.GetControlNetBounds().Min.X);
        var separation = rightMin - leftMax;
        await Assert.That(leftMax).IsEqualTo(sentinel);
        await Assert.That(separation).IsGreaterThan(Math.Max(leftBody.Tolerance, rightBody.Tolerance));
        await Assert.That(separation).IsLessThan(leftBody.Tolerance + rightBody.Tolerance);

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints([record], [left, right], 0,
            out var records, out var failure)).IsFalse();
        await Assert.That(records).IsEmpty();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadJointBatchRefusal.UnprovedSeparation);
    }

    /// <summary>Identifies malformed selections without returning any detached body.</summary>
    [Test]
    [Arguments("empty", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("sagitta", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("same-body", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("body", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("edge", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("face-index", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("leg", WeldBeadJointBatchRefusal.InvalidInput)]
    [Arguments("duplicate", WeldBeadJointBatchRefusal.DuplicateEdge)]
    [Arguments("shared-end", WeldBeadJointBatchRefusal.SharedEndpoint)]
    [Arguments("face-pair", WeldBeadJointBatchRefusal.JointGeometry)]
    [Arguments("outside", WeldBeadJointBatchRefusal.JointGeometry)]
    public async Task Should_refuse_unsupported_or_invalid_selection(string scenario, WeldBeadJointBatchRefusal reason)
    {
        var body = Part(0);
        var record = BrepConverter.ToRecord(body);
        var left = Select(body, 0, 45, 6, 6, floorFirst: true);
        BrepRecord[] sources = scenario == "same-body" ? [record, record] : [record];
        WeldBeadJointRecord[] joints = scenario switch
        {
            "empty" => [],
            "body" => [left with { BodyIndex = 1 }],
            "edge" => [left with { EdgeIndex = body.Edges.Length }],
            "face-index" => [left with { SecondSupport = body.Faces.Length }],
            "leg" => [left with { FirstLeg = Math.BitIncrement(1e6) }],
            "duplicate" => [left, left],
            "shared-end" => [left, left with { EdgeIndex = Adjacent(body, left.EdgeIndex) }],
            "face-pair" => [left with { SecondSupport = left.FirstSupport }],
            "outside" => [Select(body, 0, 0, 6, 6, z: 0)],
            _ => [left],
        };

        await Assert.That(WeldBeadOperations.TryCreatePlanarWeldBeadsForJoints(sources, joints,
            scenario == "sagitta" ? double.NaN : 0, out var records, out var failure)).IsFalse();
        await Assert.That(records).IsEmpty();
        await Assert.That(failure.Reason).IsEqualTo(reason);
    }

    private static async Task CheckSolid(Brep body, int components, double volume)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((components, 0));
        await Assert.That(body.Faces.Length).IsEqualTo(5 * components);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-7);
    }

    private static Brep Read(BrepRecord value) =>
        BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(value))!, validateTopology: true);

    private static Brep Part(double x, bool channel = false)
    {
        (double X, double Z)[] cross = channel
            ? [(0, 0), (100, 0), (100, 60), (55, 60), (55, 10), (45, 10), (45, 60), (0, 60)]
            : [(0, 0), (100, 0), (100, 10), (55, 10), (55, 60), (45, 60), (45, 10), (0, 10)];
        var section = Array.ConvertAll(cross, p => new Point3d(x + p.X, 100, p.Z));
        var edges = section.Select((p, i) => new LineSegment3d(p, section[(i + 1) % section.Length]).ToBSplineCurve()).ToArray();
        return BrepPrimitives.CreateLinearSweep(edges, new(0, -1, 0), 100);
    }

    private static WeldBeadJointRecord Select(Brep body, int bodyIndex, double x, double first, double second, bool? floorFirst = null,
        double z = 10)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
            if (midpoint.OffsetFrom(new(x, 50, z)).Length > 1e-8)
                continue;
            if (floorFirst is not bool prioritizeFloor)
                return new(bodyIndex, i, first, second);
            var radial = body.GetRadialEdgeUses(new(i));
            var surface = body.GetFace(radial[0].Face).Surface;
            var uv = surface.ActiveSurfaceBounds.Midpoint;
            var firstIsFloor = Math.Abs(surface.Evaluate(uv.X, uv.Y).Z - z) < 1e-8;
            var primary = firstIsFloor == prioritizeFloor ? 0 : 1;
            return new(bodyIndex, i, first, second, radial[primary].Face.Index, radial[1 - primary].Face.Index);
        }
        throw new InvalidOperationException("The selected longitudinal edge is missing.");
    }

    private static int Adjacent(Brep body, int index)
    {
        var vertex = body.Edges[index].StartVertex!.Value;
        for (var i = 0; i < body.Edges.Length; i++)
            if (i != index && (body.Edges[i].StartVertex == vertex || body.Edges[i].EndVertex == vertex))
                return i;
        throw new InvalidOperationException("A cap edge must meet the selected joint.");
    }
}
