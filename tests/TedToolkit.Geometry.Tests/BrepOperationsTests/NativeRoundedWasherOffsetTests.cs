// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays issue_13685_tube_folds.rs using the pinned rotational-sweep input.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRoundedWasherOffsetTests
{
    /// <summary>Builds the pinned regular ridge tube while preserving the open coaxial bore.</summary>
    [Test]
    public async Task Should_grow_the_washer_and_leave_the_ridge_tube_clear_of_the_axis()
    {
        var source = CreateWasher();
        source.ValidateTopology(requireMatchingTrimParameters: true);

        var result = BrepOperations.OffsetSolidWithRoundedEdges(source, .75, 1e-5);

        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 18, 10));

        // Integrate the five parallel segments and five circular joins in the expanded meridian.
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(230.64504064339766).Within(1e-5);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(233.74524008152912).Within(1e-5);
        await Assert.That(body.ClosestPointTo(new(.25, 0, 0), 1e-7) is { Distance: <= 1e-7 }).IsTrue();
        var axis = RequireRegion(default);
        await Assert.That(body.GetRegion(axis).IsExterior).IsTrue();
        await Assert.That(RequireRegion(new(.125, 0, 0))).IsEqualTo(axis);
        await Assert.That(body.GetRegion(RequireRegion(new(.5, 0, 0))).IsVoid).IsFalse();

        BrepRegionId RequireRegion(Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region ??
            throw new InvalidOperationException($"Could not classify the rounded washer witness {point}.");
    }

    /// <summary>Names the inner source edge whose round folds at the axis even while the displaced cones remain regular.</summary>
    [Test]
    [Arguments(1.1)]
    [Arguments(1.25)]
    [Arguments(1.3)]
    public async Task Should_refuse_the_folding_ridge_tube_by_its_source_edge(double distance)
    {
        var source = CreateWasher();
        var error = await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(source, distance, 1e-5))
            .Throws<BrepOffsetTubeFoldException>() ?? throw new InvalidOperationException("Missing ridge-tube diagnostic.");
        await Assert.That(error.Edge).IsEqualTo(FindRidge(source));
        await Assert.That(error.Distance).IsEqualTo(distance);
        await Assert.That(error.IsProvenFold).IsTrue();
        await Assert.That(error.ProvedRegularRetryDistance is > .5 and <= 1).IsTrue();

        if (distance == 1.25)
        {
            // This pinned input also completes the solid after using its certified retry.
            var retry = BrepOperations.OffsetSolidWithRoundedEdges(source, error.ProvedRegularRetryDistance!.Value, 1e-5);
            retry.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(retry, validateTopology: true);
            await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(restored.GetMaterialCensus()).IsEqualTo((1, 0));
        }
    }

    /// <summary>Distinguishes insufficient clearance just below the ridge radius from a proved fold just above it.</summary>
    [Test]
    [Arguments(1 - 1e-12, false)]
    [Arguments(1 + 1e-12, true)]
    public async Task Should_report_the_certified_outcome_near_the_ridge_radius(double distance, bool provedFold)
    {
        var source = CreateWasher();

        var error = await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(source, distance, 1e-5))
            .Throws<BrepOffsetTubeFoldException>() ?? throw new InvalidOperationException("Missing ridge-tube diagnostic.");

        await Assert.That(error.Edge).IsEqualTo(FindRidge(source));
        await Assert.That(error.Distance).IsEqualTo(distance);
        await Assert.That(error.IsProvenFold).IsEqualTo(provedFold);
        await Assert.That(error.ProvedRegularRetryDistance is > .5 and <= 1).IsTrue();
    }

    /// <summary>Grows the native radius-one cylinder by three without treating its away-facing rim tubes as folds.</summary>
    [Test]
    public async Task Should_grow_away_facing_rim_tubes_by_more_than_the_source_radius()
    {
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 1));

        var result = BrepOperations.OffsetSolidWithRoundedEdges(source, 3, 1e-5);

        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    /// <summary>Preserves the unsupported boundary when a seam has explicit native carrier provenance without a basis.</summary>
    [Test]
    public async Task Should_refuse_a_washer_with_an_explicit_native_carrier_and_no_basis()
    {
        var source = CreateWasher();
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var seam = Enumerable.Range(0, source.Edges.Length).First(index =>
            source.Edges[index].Curve is SplineCurveRecord { Degree: 1, Controls.Length: 2 });
        var edges = body.Edges.ToArray();
        edges[seam] = edges[seam].WithNativeCarrier(bareLine: false);
        var bound = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
        var marked = BrepConverter.ToRecordWithRadialUses(bound);
        NativeEdgeCarrierRecord? carrier = marked.Edges[seam].NativeCarrier;
        await Assert.That(carrier is { Kind: NativeEdgeCarrierKind.Spline, BareLineBasis: null }).IsTrue();
        var restored = BrepConverter.ToKernel(marked, validateTopology: true);
        await Assert.That(restored.GetEdge(new(seam)).IsNativeBareLine is false).IsTrue();

        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(marked, .75, 1e-5)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses a washer whose face attribute cannot be retained by the revolved result.</summary>
    [Test]
    public async Task Should_refuse_to_replace_an_attributed_washer_boundary()
    {
        var source = CreateWasher();
        var face = source.Faces[0] with { MassAttribute = new MassAttributeRecord(1, .1) };
        var attributed = source with { Faces = source.Faces.SetItem(0, face) };

        await Assert.That(() => BrepOperations.OffsetSolidWithRoundedEdges(attributed, .75, 1e-5)).Throws<NotSupportedException>();
    }

    private static BrepEdgeId FindRidge(BrepRecord record)
    {
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        return Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(id =>
        {
            var bound = body.GetEdgeBounds(id, BrepBoundsMode.Tight);
            return Math.Abs(bound.Max.X - 1) <= 1e-6 && Math.Abs(bound.Min.Z) <= 1e-6 && Math.Abs(bound.Max.Z) <= 1e-6;
        });
    }

    private static BrepRecord CreateWasher()
    {
        Point3d[] corners = [new(2, 0, -1), new(4, 0, -1), new(4, 0, 1), new(2, 0, 1), new(1, 0, 0)];
        var lines = Enumerable.Range(0, corners.Length).Select(index =>
            new LineSegment3d(corners[index], corners[(index + 1) % corners.Length]).ToBSplineCurve()).ToArray();
        return BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateRotationalSweep(lines, default, new(0, 0, 1), 360));
    }
}
