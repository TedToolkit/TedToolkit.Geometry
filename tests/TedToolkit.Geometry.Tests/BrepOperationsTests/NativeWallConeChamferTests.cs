// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the second chamfer on the wall/cone edge in SolidCore #19967.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeWallConeChamferTests
{
    private const double CylinderRadius = 81.25;

    [Test]
    public async Task Should_chamfer_the_wall_and_cone_made_by_the_original_first_chamfer()
    {
        var (source, body, edge) = ReadFirstChamfer();
        var sourceBytes = JsonSerializer.Serialize(source);
        var before = body.GetVolume(1e-9);
        await Assert.That(before).IsEqualTo(2393.327639077651).Within(1e-6);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamferWithRefusal(body, edge, .5, out var kernel,
            out var created, out var kernelRefusal)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdgeWithRefusal(source, edge, .5, out var portable, out var face, out var refusal)).IsTrue();
        await Assert.That(kernelRefusal).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That(created.Index).IsEqualTo(7);
        await Assert.That(face).IsEqualTo(created);
        if (kernel is null || portable is null)
            throw new InvalidOperationException("The two ordinary chamfer entries must reach the real wall/cone cut.");

        var exported = BrepConverter.ToRecordWithRadialUses(kernel);
        await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(JsonSerializer.Serialize(exported));
        var read = ReadStrict(portable);
        await Assert.That((read.Faces.Length, read.Edges.Length, read.Vertices.Length, read.Loops.Length)).IsEqualTo((8, 18, 12, 8));
        await Assert.That(read.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();

        // SolidCore #19967 independently bounds the lost material by the
        // triangular .5-setback section and its two oblique ends.
        var removed = before - read.GetVolume(1e-9);
        await Assert.That(removed).IsGreaterThanOrEqualTo(.264);
        await Assert.That(removed).IsLessThanOrEqualTo(.445);
        await CheckMaterial(body, new(3.7, 23.9, 1), isVoid: false);
        await CheckMaterial(read, new(3.7, 23.9, 1), isVoid: true);
        await CheckMaterial(read, new(5, 23.9, 1), isVoid: false);
        await Assert.That(read.GetFace(face).Surface.DegreeV).IsEqualTo(1);

        foreach (var id in new[] { 0, 3, 11, 12 })
            await CheckEdgeClock(source, portable, id, shortened: true);
        foreach (var id in new[] { 2, 7, 8, 10, 14 })
            await CheckEdgeClock(source, portable, id, shortened: false);

        // The floor and upper cylindrical ribs share the actual two source owners.
        await CheckRib(source, portable, read, new(16), oldOwner: 0);
        await CheckRib(source, portable, read, new(17), oldOwner: 5);
        for (var index = 0; index < source.Faces.Length; index++)
            await Assert.That(JsonSerializer.Serialize(portable.Faces[index])).IsEqualTo(JsonSerializer.Serialize(source.Faces[index]));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(sourceBytes);
    }

    [Test]
    public async Task Should_read_the_default_successor_after_the_first_chamfer_at_a_coarser_tolerance()
    {
        var (source, _, edge) = ReadFirstChamfer(1e-6);
        await Assert.That(BrepOperations.TryChamferOpenEdge(source, edge, .5, out var portable, out var face, out var refusal))
            .IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(face.Index).IsEqualTo(7);
        if (portable is null)
            throw new InvalidOperationException("The first conical patch must keep its wall guide usable by the default operation.");
        var result = ReadStrict(portable);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(2392.929599549328).Within(1e-6);
    }

    [Test]
    public async Task Should_refuse_a_wider_request_without_moving_the_first_chamfers_ends()
    {
        var (source, body, edge) = ReadFirstChamfer();
        var comparison = JsonSerializer.Serialize(source);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, edge, 2, out var kernel, out _)).IsFalse();
        await Assert.That(BrepOperations.TryChamferOpenEdge(source, edge, 2, out var portable, out _, out _)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(portable).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(comparison);
    }

    private static async Task CheckEdgeClock(BrepRecord source, BrepRecord result, int edge, bool shortened)
    {
        var old = source.Edges[edge];
        var held = result.Edges[edge];
        await Assert.That(JsonSerializer.Serialize(held.Curve)).IsEqualTo(JsonSerializer.Serialize(old.Curve));
        var interval = new ParameterInterval(held.Start, held.End);
        var original = new ParameterInterval(old.Start, old.End);
        if (shortened)
        {
            await Assert.That(interval.IsContainedBy(original)).IsTrue();
            await Assert.That(interval.Length).IsLessThan(original.Length);
            await Assert.That(interval.Min == original.Min || interval.Max == original.Max).IsTrue();
        }
        else
            await Assert.That(interval).IsEqualTo(original);
        if (old.Uses is not { } oldUses || held.Uses is not { } newUses)
            throw new InvalidOperationException("The complete original radial uses must remain present.");
        await Assert.That(newUses.Length).IsEqualTo(2);
        foreach (var use in oldUses)
        {
            var match = newUses.Single(candidate => candidate.Face == use.Face &&
                candidate.LoopIndex == use.LoopIndex && candidate.IsUpper == use.IsUpper);
            var prior = ReadTrim(source, use);
            var current = ReadTrim(result, match);
            await Assert.That(JsonSerializer.Serialize(current.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(prior.ParameterCurve));
            if (shortened)
                await Assert.That(current.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(held.Start, held.End));
            else
                await Assert.That(current.ParameterInterval == prior.ParameterInterval).IsTrue();
        }
    }

    private static async Task CheckRib(BrepRecord source, BrepRecord result, Brep body, BrepEdgeId rib, int oldOwner)
    {
        if (result.Edges[rib.Index].Uses is not { } uses)
            throw new InvalidOperationException("The new rib must be used by both faces.");
        await Assert.That(uses.Select(use => use.Face).Order().SequenceEqual(new[] { oldOwner, source.Faces.Length })).IsTrue();
        var edge = body.GetEdge(rib);
        var span = edge.Interval;
        foreach (var use in uses)
        {
            var face = body.GetFace(new(use.Face));
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.ParameterCurve is not { } parameters)
                throw new InvalidOperationException("The new rib must retain both same-parameter lifts in strict exchange.");
            await Assert.That(new ParameterInterval(parameters.DomainStart, parameters.DomainEnd)).IsEqualTo(span);
            for (var i = 0; i <= 16; i++)
            {
                var u = span.Evaluate(i / 16d);
                var side = i == 16 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = parameters.Evaluate(u, side);
                var gap = edge.Curve.Evaluate(u, side).OffsetFrom(face.Surface.Evaluate(uv.X, uv.Y)).Length;
                await Assert.That(gap).IsLessThanOrEqualTo(1e-8);
            }
        }
    }

    private static TrimRecord ReadTrim(BrepRecord body, EdgeUseReferenceRecord use) =>
        body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static async Task CheckMaterial(Brep body, Point3d point, bool isVoid)
    {
        var classification = body.ClassifyPoint(point);
        await Assert.That(classification.Region is { } region && body.GetRegion(region).IsVoid == isVoid).IsTrue();
    }

    private static (BrepRecord Source, Brep Body, BrepEdgeId Edge) ReadFirstChamfer(double? firstTolerance = null)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-1, 0, 0)), 13, 24, 9);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(CylinderRadius, 4, -1)), CylinderRadius, 11);
        var clipped = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(block), BrepConverter.ToRecordWithRadialUses(cylinder),
            BrepBooleanOperation.Intersection) ?? throw new InvalidOperationException("The native block and cylinder must intersect.");
        var body = ReadStrict(clipped);
        var floor = new Point3d(CylinderRadius - Math.Sqrt(CylinderRadius * CylinderRadius - 64), 12, 0);
        if (body.ClosestEdgeTo(floor) is not { Edge: { } floorEdge, Distance: < 1e-8 })
            throw new InvalidOperationException("The original floor guide must exist.");
        BrepRecord first;
        if (firstTolerance is { } tolerance)
        {
            if (!ExactRoundBuilder.TryInsertOpenChamfer(body, floorEdge, 2, out var made, out _, tolerance))
                throw new InvalidOperationException("The first chamfer must make the cone at the supplied tolerance.");
            first = BrepConverter.ToRecordWithRadialUses(made);
        }
        else
        {
            if (!BrepOperations.TryChamferOpenEdge(clipped, floorEdge, 2, out var portable, out _, out _))
                throw new InvalidOperationException("The ordinary first chamfer must make the cone.");
            first = portable;
        }
        var precursor = ReadStrict(first);
        var rho = CylinderRadius - 1;
        var wall = new Point3d(CylinderRadius - Math.Sqrt(rho * rho - 400), 24, 1);
        if (precursor.ClosestEdgeTo(wall) is not { Edge: { } edge, Distance: < 1e-8 })
            throw new InvalidOperationException("The native wall/cone guide must exist on the ordinary first result.");
        return (first, precursor, edge);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))
            ?? throw new InvalidOperationException("The B-rep snapshot must survive strict JSON exchange.");
        BrepConverter.ValidateRecord(copy);
        copy.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(copy, validateTopology: true);
    }
}
