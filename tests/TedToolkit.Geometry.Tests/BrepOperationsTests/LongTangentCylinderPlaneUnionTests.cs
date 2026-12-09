// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore/tests/boolean_api.rs::issue_21104_cylinder_sunk_the_contact_tolerance_on_its_seam_unions_as_tangent.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class LongTangentCylinderPlaneUnionTests
{
    private const double Contact = 1e-5;
    private const double Radius = 5;
    private const double Length = 50;

    /// <summary>Welds only the middle of the cylinder seam and retains its two outboard portions and both materials.</summary>
    [Test]
    [Arguments(9e-6, true)]
    [Arguments(9e-6, false)]
    [Arguments(Contact, true)]
    [Arguments(Contact, false)]
    public async Task Should_retain_the_two_long_seam_overhangs_at_tangent_contact(double depth, bool cylinderFirst)
    {
        var (first, second) = Operands(depth, cylinderFirst);
        var area = Radius * Radius * Math.Acos(1 - depth / Radius) -
            (Radius - depth) * Math.Sqrt(depth * (2 * Radius - depth));
        var expectedVolume = 12_000 + Math.PI * Radius * Radius * Length - 40 * area;
        var result = Brep.Boolean(first, second, BrepBooleanOperation.Union, Contact);

        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((10, 19, 12));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(result.IsClosedTouchingSolids).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6 * expectedVolume);

        var edgeIds = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var seam = edgeIds.Single(id => result.GetRadialEdgeUses(id).Length == 4);
        await Assert.That(edgeIds.Count(id => result.GetRadialEdgeUses(id).Length == 2)).IsEqualTo(18);
        var edge = result.GetEdge(seam);
        var bounds = edge.Interval;
        var z = 15 - depth - Radius;
        await Assert.That(bounds).IsEqualTo(new ParameterInterval(.1, .9));
        await Assert.That(edge.Curve.Evaluate(bounds.Min)).IsEqualTo(new Point3d(0, 15, z));
        await Assert.That(edge.Curve.Evaluate(bounds.Max)).IsEqualTo(new Point3d(40, 15, z));
        var uses = result.GetRadialEdgeUses(seam).ToArray();
        var wallUses = uses.Where(use => result.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel).ToArray();
        var panelUses = uses.Where(use => result.GetFace(use.Face).Plane is not null).ToArray();
        await Assert.That((wallUses.Length, panelUses.Length)).IsEqualTo((2, 2));
        var wall = wallUses[0].Face;
        await Assert.That(wallUses[1].Face).IsEqualTo(wall);
        await Assert.That(wallUses[0].IsUpper != wallUses[1].IsUpper && panelUses[0].Face != panelUses[1].Face).IsTrue();
        var order = result.CheckEdgeRadialOrder(seam);
        await Assert.That(order.Status).IsEqualTo(BrepEdgeRadialOrderStatus.Ordered);
        await Assert.That(order.UsesStepOff).IsTrue();

        var leading = FindTail(new(0, bounds.Min));
        var trailing = FindTail(new(bounds.Max, 1));
        await Assert.That(leading.EndVertex == edge.StartVertex && trailing.StartVertex == edge.EndVertex).IsTrue();
        await Assert.That(leading.Curve.Evaluate(0)).IsEqualTo(new Point3d(-5, 15, z));
        await Assert.That(trailing.Curve.Evaluate(1)).IsEqualTo(new Point3d(45, 15, z));
        foreach (var use in uses)
        {
            var face = result.GetFace(use.Face);
            var trim = result.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            await Assert.That(bounds.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd)).IsTrue();
            var uv = result.EvaluateParameterTrim(trim, .5);
            var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(lift.OffsetFrom(edge.Curve.Evaluate(bounds.Midpoint)).Length)
                .IsLessThanOrEqualTo(edge.Tolerance);
        }

        var portable = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(first),
            BrepConverter.ToRecordWithRadialUses(second), BrepBooleanOperation.Union, Contact);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That((portable.Faces.Length, portable.Edges.Length, portable.Vertices.Length)).IsEqualTo((10, 20, 14));
        await Assert.That(portable.Shells.Select(shell => shell.Faces.Length).Order().SequenceEqual([3, 7])).IsTrue();
        await Assert.That(portable.GetMaterialRegionContacts().Single().Kind).IsEqualTo(MaterialContactKind.Edge);
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(1e-6 * expectedVolume);

        BrepEdge FindTail(ParameterInterval interval)
        {
            var id = edgeIds.Single(candidate =>
            {
                var tail = result.GetEdge(candidate);
                return tail.Interval == interval && Equals(tail.Curve, edge.Curve) &&
                    result.GetRadialEdgeUses(candidate) is [var a, var b] && a.Face == wall && b.Face == wall &&
                    a.IsUpper != b.IsUpper;
            });
            return result.GetEdge(id);
        }
    }

    /// <summary>Leaves a penetration beyond the contact band to ordinary transverse union classification.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_not_weld_the_middle_seam_beyond_the_contact_band(bool cylinderFirst)
    {
        var (first, second) = Operands(1.1e-5, cylinderFirst);
        await CheckTransverse(() => Brep.Boolean(first, second, BrepBooleanOperation.Union, Contact));
        var firstRecord = BrepConverter.ToRecordWithRadialUses(first);
        var secondRecord = BrepConverter.ToRecordWithRadialUses(second);
        await CheckTransverse(() => BrepConverter.ToKernel(
            BrepOperations.Boolean(firstRecord, secondRecord, BrepBooleanOperation.Union, Contact), validateTopology: true));
    }

    private static async Task CheckTransverse(Func<Brep> operation)
    {
        Brep result;
        try
        {
            result = operation();
        }
        catch (Exception error) when (error is NotSupportedException or InvalidOperationException)
        {
            return;
        }
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.IsManifoldSolid).IsTrue();
    }

    private static (Brep First, Brep Second) Operands(double depth, bool cylinderFirst)
    {
        if (!Frame3d.TryCreateOrthonormal(new(-5, 15, 15 - depth), new(0, 0, -1), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The pinned cylinder frame is not representable.");
        var cylinder = BrepPrimitives.CreateCylinder(frame, Radius, Length);
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 10);
        return cylinderFirst ? (cylinder, block) : (block, cylinder);
    }
}
