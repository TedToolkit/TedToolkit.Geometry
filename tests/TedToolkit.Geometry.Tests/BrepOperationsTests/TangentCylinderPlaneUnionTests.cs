using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TangentCylinderPlaneUnionTests
{
    private const double Contact = 1e-5;

    /// <summary>Retains both materials and the flush axial seam through Kernel and portable Boolean union.</summary>
    [Test]
    [Arguments(1d, 0d, 0d)]
    [Arguments(1d, 1e-6, 0d)]
    [Arguments(1d, 5e-6, 0d)]
    [Arguments(1d, 9e-6, 0d)]
    [Arguments(1d, Contact, 0d)]
    [Arguments(1d, Contact, 1d)]
    [Arguments(.01, 5e-6, 0d)]
    [Arguments(.002, 5e-6, 0d)]
    public async Task Should_union_the_native_cylinder_and_box_with_a_tangent_edge(double radius, double depth, double shiftX)
    {
        // solidcore/tests/boolean_api.rs::issue_18639_box_face_inside_a_cylinder_wall_unions_as_tangent.
        var (cylinder, box) = Operands(radius, depth, shiftX);
        var circleSegment = radius * radius * Math.Acos(1 - depth / radius) -
            (radius - depth) * Math.Sqrt(depth * (2 * radius - depth));
        var expected = 1 + Math.PI * radius * radius - circleSegment;
        var seamX = radius + shiftX;
        var representedDepth = seamX - (radius - depth + shiftX);
        var cylinderRecord = BrepConverter.ToRecordWithRadialUses(cylinder);
        var boxRecord = BrepConverter.ToRecordWithRadialUses(box);
        foreach (var cylinderFirst in new[] { true, false })
        {
            var result = cylinderFirst ? Brep.Boolean(cylinder, box, BrepBooleanOperation.Union, Contact) :
                Brep.Boolean(box, cylinder, BrepBooleanOperation.Union, Contact);
            await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((10, 17, 10));
            await Assert.That(result.GetMaterialCensus()).IsEqualTo((2, 0));
            await Assert.That(result.IsClosedTouchingSolids).IsTrue();
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expected).Within(1e-6 * expected);

            var seam = FindSharedEdge(result);
            var entity = result.GetEdge(seam);
            var uses = result.GetRadialEdgeUses(seam).ToArray();
            var wall = uses.Where(use => result.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel).ToArray();
            var panel = uses.Where(use => result.GetFace(use.Face).Plane is not null).ToArray();
            await Assert.That((wall.Length, panel.Length)).IsEqualTo((2, 2));
            await Assert.That(wall[0].Face).IsEqualTo(wall[1].Face);
            await Assert.That(wall[0].IsUpper != wall[1].IsUpper && panel[0].Face != panel[1].Face).IsTrue();
            await Assert.That(result.CheckEdgeRadialOrder(seam).Status).IsEqualTo(BrepEdgeRadialOrderStatus.Ordered);
            await Assert.That(entity.Curve.Evaluate(entity.Interval.Min)).IsEqualTo(new Point3d(seamX, 0, 0));
            await Assert.That(entity.Curve.Evaluate(entity.Interval.Max)).IsEqualTo(new Point3d(seamX, 0, 1));
            await Assert.That(result.Tolerance).IsEqualTo(Contact);
            if (shiftX == 1)
            {
                await Assert.That(representedDepth).IsGreaterThan(Contact);
                await Assert.That(entity.Tolerance).IsGreaterThan(Contact);
                await Assert.That(entity.Tolerance).IsLessThanOrEqualTo(representedDepth + 1e-14);
                await Assert.That(result.Edges.ToArray().Where((_, i) => i != seam.Index)
                    .All(edge => edge.Tolerance <= Contact)).IsTrue();
            }
            foreach (var use in uses)
            {
                var face = result.GetFace(use.Face);
                var trim = result.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That(entity.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd)).IsTrue();
                var uv = result.EvaluateParameterTrim(trim, .5);
                var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                var midpoint = entity.Curve.Evaluate(entity.Interval.Midpoint);
                await Assert.That(lift.OffsetFrom(midpoint).Length).IsLessThanOrEqualTo(entity.Tolerance);
            }

            var portable = cylinderFirst ? BrepOperations.Boolean(cylinderRecord, boxRecord, BrepBooleanOperation.Union, Contact) :
                BrepOperations.Boolean(boxRecord, cylinderRecord, BrepBooleanOperation.Union, Contact);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(portable, validateTopology: true);
            await Assert.That((portable.Faces.Length, portable.Edges.Length, portable.Vertices.Length)).IsEqualTo((10, 18, 12));
            await Assert.That(portable.GetMaterialRegionContacts().Single().Kind).IsEqualTo(MaterialContactKind.Edge);
            await Assert.That(restored.GetMaterialCensus()).IsEqualTo((2, 0));
            await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(expected).Within(1e-6 * expected);
        }
    }

    /// <summary>Checks every radial origin and detects a wrong cycle that still has adjacent tangent faces.</summary>
    [Test]
    public async Task Should_report_a_swapped_tangent_pair_for_every_radial_cycle_rotation()
    {
        var (cylinder, box) = Operands(1, 5e-6);
        var source = Brep.Boolean(cylinder, box, BrepBooleanOperation.Union, Contact);
        var id = FindSharedEdge(source);
        var cycle = source.GetRadialEdgeUses(id).ToArray();
        var parameter = source.GetEdge(id).Interval.Evaluate(.456);
        var directions = cycle.Select(use => source.TryGetEdgeUseBinormal(use, parameter, new(use.Face, use.IsUpper), out var frame)
            ? frame.Binormal : throw new InvalidOperationException("The shared seam has no boundary binormal.")).ToArray();
        var tieLimit = Math.Cos(Math.PI / 360);
        var first = Enumerable.Range(0, cycle.Length).First(i => directions[i].Dot(directions[(i + 1) % cycle.Length]) > tieLimit);
        var next = (first + 1) % cycle.Length;
        var bad = (BrepEdgeUseReference[])cycle.Clone();
        // Reversing the neighboring tangent pair leaves its two faces adjacent, including across a cyclic origin.
        (bad[first], bad[next]) = (bad[next], bad[first]);
        for (var rotation = 0; rotation < cycle.Length; rotation++)
        {
            var valid = WithCycle(source, id, cycle, rotation);
            var ordered = valid.CheckEdgeRadialOrder(id);
            await Assert.That(ordered.Status).IsEqualTo(BrepEdgeRadialOrderStatus.Ordered);
            await Assert.That(ordered.UsesStepOff).IsTrue();

            var invalid = WithCycle(source, id, bad, rotation);
            var reversed = invalid.CheckEdgeRadialOrder(id);
            await Assert.That(reversed.UsesStepOff).IsTrue();
            await Assert.That(reversed.Status).IsEqualTo(BrepEdgeRadialOrderStatus.OutOfOrder);
            await Assert.That(invalid.CheckBrep(BrepValidationLevel.Full).Findings.Any(finding =>
                finding.Kind == BrepValidationKind.EdgeRadialOrder && finding.Index == id.Index)).IsTrue();
        }
    }

    /// <summary>Leaves a true transverse cut to ordinary classification outside the tangent contact band.</summary>
    [Test]
    [Arguments(1.1e-5, 0d)]
    [Arguments(1.1e-5, 1d)]
    [Arguments(3.5e-5, 0d)]
    public async Task Should_not_publish_an_out_of_band_overlap_as_two_tangent_materials(double depth, double shiftX)
    {
        var (cylinder, box) = Operands(1, depth, shiftX);
        foreach (var cylinderFirst in new[] { true, false })
        {
            var first = cylinderFirst ? cylinder : box;
            var second = cylinderFirst ? box : cylinder;
            await CheckTransverseResult(() => Brep.Boolean(first, second, BrepBooleanOperation.Union, Contact));
            var firstRecord = BrepConverter.ToRecordWithRadialUses(first);
            var secondRecord = BrepConverter.ToRecordWithRadialUses(second);
            await CheckTransverseResult(() => BrepConverter.ToKernel(
                BrepOperations.Boolean(firstRecord, secondRecord, BrepBooleanOperation.Union, Contact), validateTopology: true));
        }
    }

    private static async Task CheckTransverseResult(Func<Brep> operation)
    {
        Brep result;
        try
        {
            result = operation();
        }
        catch (Exception error) when (error is NotSupportedException or InvalidOperationException)
        {
            // Classification remains responsible for accepting or refusing the transverse overlap.
            return;
        }
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.IsManifoldSolid).IsTrue();
    }

    private static (Brep Cylinder, Brep Box) Operands(double radius, double depth, double shiftX = 0) =>
        (BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(shiftX, 0, 0)), radius, 1),
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(radius - depth + shiftX, -.5, 0)), 1, 1, 1));

    private static BrepEdgeId FindSharedEdge(Brep body) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.GetRadialEdgeUses(id).Length == 4);

    private static Brep WithCycle(Brep source, BrepEdgeId edge, BrepEdgeUseReference[] cycle, int rotation)
    {
        var authored = Enumerable.Range(0, source.Edges.Length).Select(source.GetAuthoredRadialUses).ToArray();
        authored[edge.Index] = [.. cycle.AsSpan(rotation), .. cycle.AsSpan(0, rotation)];
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray(), authored, tolerance: source.Tolerance);
    }
}
