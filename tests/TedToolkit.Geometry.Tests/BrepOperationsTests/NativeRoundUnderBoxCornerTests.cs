// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original translated placements of SolidCore #18461.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRoundUnderBoxCornerTests
{
    private const double FirstRadius = .7;
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(.665)]
    [Arguments(.6895)]
    [Arguments(.693)]
    [Arguments(.6972)]
    public async Task Should_prepare_the_same_small_polar_clock_on_the_two_original_placements(double radius)
    {
        foreach (var far in new[] { false, true })
        {
            var (source, record, guides) = BuildNativeCorner(far);
            var snapshot = JsonSerializer.Serialize(record);
            await Assert.That(guides.Select(id => id.Index).SequenceEqual([12, 3, 15])).IsTrue();
            await Assert.That(ExactRoundBuilder.TryPrepareRoundUnderBoxCorner(source, guides, radius, Tolerance,
                default, out var prepared)).IsTrue();
            var site = prepared ?? throw new InvalidOperationException("The regular lower clock must prepare on both placements.");
            await Assert.That(site.Floor.Index).IsEqualTo(3);
            await Assert.That(site.Arms.Select(arm => arm.Wall.Index).SequenceEqual([5, 1, 8])).IsTrue();
            await Assert.That(site.Arms.Select(arm => arm.Guide).SequenceEqual(guides.Reverse())).IsTrue();
            var central = site.Arms[1];
            var torus = central.Label as TorusFaceLabel ?? throw new InvalidOperationException("The central patch must be the actual torus.");
            await Assert.That(torus.MajorRadius).IsEqualTo(FirstRadius - radius).Within(1e-14);
            await Assert.That(torus.MinorRadius).IsEqualTo(radius);
            await Assert.That(torus.MajorRadius).IsGreaterThan(0);
            await Assert.That(central.Surface.ActiveSurfaceBounds.U).IsEqualTo(source.GetEdge(guides[1]).Interval);
            await Assert.That((central.WallTrim.DomainStart, central.WallTrim.DomainEnd)).IsEqualTo((0d, 1d));
            await Assert.That(central.WallTrim.Evaluate(0).X).IsEqualTo(0d);
            await Assert.That(central.WallTrim.Evaluate(1).X).IsEqualTo(1d);

            await CheckEnd(source, site.Start);
            await CheckEnd(source, site.End);
            await CheckClip(source, site.FirstJoint.Upright);
            await CheckClip(source, site.LastJoint.Upright);
            var section = new ParameterInterval(0, 1);
            var front = site.Arms[0].Surface;
            var rear = site.Arms[2].Surface;
            await Assert.That(site.FirstJoint.Section.TryBoundCorrespondenceGap(section, front.CreateIsoCurveAtU(front.DomainU.End),
                section, out var firstGap)).IsTrue();
            await Assert.That(firstGap).IsLessThanOrEqualTo(site.SourceRoundoff);
            await Assert.That(site.LastJoint.Section.TryBoundCorrespondenceGap(section, rear.CreateIsoCurveAtU(rear.DomainU.Start),
                section, out var lastGap)).IsTrue();
            await Assert.That(lastGap).IsLessThanOrEqualTo(site.SourceRoundoff);

            foreach (var arm in site.Arms)
            {
                await CheckLift(source.GetFace(site.Floor), arm.Surface.CreateIsoCurveAtV(0), arm.FloorTrim);
                await CheckLift(source.GetFace(arm.Wall), arm.Surface.CreateIsoCurveAtV(1), arm.WallTrim);
            }
            await Assert.That(ExactRoundBuilder.TryPrepareRoundUnderBoxCorner(source, guides.Reverse().ToArray(), radius,
                Tolerance, default, out var reverse)).IsTrue();
            var reversed = reverse ?? throw new InvalidOperationException("Reversing input picks must keep the same geometry.");
            await Assert.That(reversed.Arms.Select(arm => arm.Guide).SequenceEqual(site.Arms.Select(arm => arm.Guide))).IsTrue();
            await Assert.That(reversed.Arms[1].Surface.ControlPoints.SequenceEqual(central.Surface.ControlPoints)).IsTrue();
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
        }
    }

    [Test]
    [Arguments(.665)]
    [Arguments(.6895)]
    [Arguments(.693)]
    [Arguments(.6972)]
    public async Task Should_close_three_tangent_bottom_rounds_in_the_original_upper_shell(double radius)
    {
        var volumes = new double[2];
        for (var placement = 0; placement < volumes.Length; placement++)
        {
            var far = placement == 1;
            var (source, input, guides) = BuildNativeCorner(far);
            var snapshot = JsonSerializer.Serialize(input);
            if (!ExactRoundBuilder.TryPrepareRoundUnderBoxCorner(source, guides, radius, Tolerance, default, out var preparation))
                throw new InvalidOperationException("The old bottom guide must prepare before the shell edit.");
            await Assert.That(ExactRoundBuilder.TryRoundUnderBoxCorner(source, guides, radius, Tolerance, default,
                out var rounded, out var made)).IsTrue();
            var result = rounded ?? throw new InvalidOperationException("The original lower shell must close.");
            await Assert.That(made.Select(face => face.Index).SequenceEqual([12, 11, 10])).IsTrue();
            var record = Exchange(result);
            var closed = JsonSerializer.Serialize(record);
            await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, guides, radius, out var kernel, out var kernelFaces,
                Tolerance)).IsTrue();
            await Assert.That(kernelFaces.SequenceEqual(made)).IsTrue();
            var rounds = guides.Select(guide => new BrepEdgeRound(guide, radius)).ToArray();
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var portable, out var portableFaces,
                out var refusal)).IsTrue();
            await Assert.That(refusal).IsNull();
            await Assert.That(portableFaces.Select(face => face.Index).SequenceEqual([10, 11, 12])).IsTrue();
            if (kernel is null || portable is null)
                throw new InvalidOperationException("Both ordinary entries must publish the complete lower rim.");
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(closed);
            await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(closed);

            if (radius == .6972)
            {
                Array.Reverse(rounds);
                var reverse = guides.Reverse().ToArray();
                await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, reverse, radius, out var reversed, out var reversedFaces,
                    Tolerance)).IsTrue();
                await Assert.That(reversedFaces.SequenceEqual(made.Reverse())).IsTrue();
                await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var reverseRecord, out var reverseFaces,
                    out var reverseRefusal)).IsTrue();
                await Assert.That(reverseRefusal).IsNull();
                await Assert.That(reverseFaces.SequenceEqual(portableFaces)).IsTrue();
                if (reversed is null || reverseRecord is null)
                    throw new InvalidOperationException("The nearest-to-focal round must publish in either order.");
                await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(reversed))).IsEqualTo(closed);
                await Assert.That(JsonSerializer.Serialize(reverseRecord)).IsEqualTo(closed);
            }

            var body = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
                .IsEqualTo((13, 28, 17, 13));
            await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
            var cap = 1 - Math.PI / 4;
            var removed = (35.7 + 14.7 - 2 * cap * FirstRadius) * cap * radius * radius -
                Math.PI / 4 * (5d / 3 - Math.PI / 2) * radius * radius * radius;
            var before = source.GetVolume(1e-9);
            var volume = body.GetVolume(1e-9);
            await Assert.That(Math.Abs(volume - (before - removed)) / before).IsLessThan(1e-9);
            volumes[placement] = volume;

            var placementFrame = Frame3d.Identity.Translate(far ? new(250.3, 120.7, -80.2) : default);
            var removedWitness = placementFrame.ToWorld(new Point3d(35.65, 3, .1));
            var retainedWitness = placementFrame.ToWorld(new Point3d(17.85, 7.35, 2));
            await Assert.That(IsMaterial(source, removedWitness)).IsTrue();
            await Assert.That(IsMaterial(body, removedWitness)).IsFalse();
            await Assert.That(IsMaterial(body, retainedWitness)).IsTrue();
            await Assert.That(body.GetFace(made[0]).SurfaceLabel is CylinderFaceLabel).IsTrue();
            await Assert.That(body.GetFace(made[2]).SurfaceLabel is CylinderFaceLabel).IsTrue();
            var torus = body.GetFace(made[1]).SurfaceLabel as TorusFaceLabel ??
                throw new InvalidOperationException("The ordinary bottom chain has a regular toroidal middle face.");
            await Assert.That(torus.MajorRadius).IsEqualTo(FirstRadius - radius).Within(1e-14);
            await Assert.That(body.GetFace(made[1]).Surface.ActiveSurfaceBounds.U).IsEqualTo(source.GetEdge(guides[1]).Interval);

            var affected = preparation.Arms.Select(arm => arm.Wall)
                .Append(preparation.Floor).Append(preparation.Start.Face).Append(preparation.End.Face).ToHashSet();
            await Assert.That(JsonSerializer.Serialize(record.Regions)).IsEqualTo(JsonSerializer.Serialize(input.Regions));
            for (var i = 0; i < input.Faces.Length; i++)
            {
                await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
                if (!affected.Contains(new(i)))
                    foreach (var loop in input.Faces[i].Loops)
                        await Assert.That(JsonSerializer.Serialize(record.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));
            }
            ExactRoundBuilder.RoundUnderBoxCornerClip[] clips = [preparation.Start.Floor, preparation.Start.Wall,
                preparation.FirstJoint.Upright, preparation.LastJoint.Upright, preparation.End.Floor, preparation.End.Wall];
            foreach (var clip in clips)
            {
                var earlier = input.Edges[clip.Edge.Index];
                var later = record.Edges[clip.Edge.Index];
                await Assert.That(JsonSerializer.Serialize(later.Curve)).IsEqualTo(JsonSerializer.Serialize(earlier.Curve));
                await Assert.That(new ParameterInterval(later.Start, later.End)).IsEqualTo(clip.Retained);
                var oldUses = earlier.Uses ?? throw new InvalidOperationException("A retained edge has both old radial uses.");
                var newUses = later.Uses ?? throw new InvalidOperationException("The clipped edge still has both original owners.");
                foreach (var use in oldUses)
                {
                    var found = newUses.Single(value => value.Face == use.Face && value.LoopIndex == use.LoopIndex && value.IsUpper == use.IsUpper);
                    var old = ReadTrim(input, use);
                    var held = ReadTrim(record, found);
                    await Assert.That(JsonSerializer.Serialize(held.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(old.ParameterCurve));
                    await Assert.That(held.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(later.Start, later.End));
                }
            }
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
        }
        await Assert.That(Math.Abs(volumes[1] - volumes[0]) / volumes[0]).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_refuse_an_axis_contact_and_an_unrelated_bottom_guide()
    {
        var (source, record, guides) = BuildNativeCorner(far: true);
        var original = JsonSerializer.Serialize(record);
        await Assert.That(ExactRoundBuilder.TryPrepareRoundUnderBoxCorner(source, guides, FirstRadius, Tolerance,
            default, out var focal)).IsFalse();
        await Assert.That(focal).IsNull();
        var different = guides.ToArray();
        different[0] = Pick(source, new(268.15, 120.7, -80.2));
        await Assert.That(ExactRoundBuilder.TryPrepareRoundUnderBoxCorner(source, different, .693, Tolerance,
            default, out var unrelated)).IsFalse();
        await Assert.That(unrelated).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, guides, FirstRadius, out var kernel, out var kernelFaces, Tolerance))
            .IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(kernelFaces.Count).IsEqualTo(0);
        var selection = guides.Select(edge => new BrepEdgeRound(edge, FirstRadius)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(record, selection, out var portable, out var portableFaces, out _))
            .IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(portableFaces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(original);
    }

    private static async Task CheckEnd(Brep source, ExactRoundBuilder.RoundUnderBoxCornerEnd end)
    {
        await CheckLift(source.GetFace(end.Face), end.Section, end.FaceTrim);
        await CheckClip(source, end.Floor);
        await CheckClip(source, end.Wall);
    }

    private static async Task CheckClip(Brep source, ExactRoundBuilder.RoundUnderBoxCornerClip clip)
    {
        var edge = source.GetEdge(clip.Edge);
        await Assert.That(clip.Retained.IsContainedBy(edge.Interval)).IsTrue();
        await Assert.That(clip.Retained.Length).IsGreaterThan(0d);
        var parameter = edge.StartVertex == clip.OriginalVertex ? clip.Retained.Min : clip.Retained.Max;
        await Assert.That(parameter > edge.Interval.Min && parameter < edge.Interval.Max).IsTrue();
        await Assert.That(edge.Curve.Evaluate(parameter)).IsEqualTo(clip.Contact);
        await Assert.That(source.GetRadialEdgeUses(clip.Edge).Length).IsEqualTo(2);
    }

    private static async Task CheckLift(BrepFace face, BSplineCurve curve, ICurve3d trim)
    {
        var clock = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        await Assert.That((trim.DomainStart, trim.DomainEnd)).IsEqualTo((clock.Min, clock.Max));
        var valid = Brep.TryBoundRoundUnderBoxCornerPlanarLift(face, curve, trim, clock, Tolerance / 2, out var lift) ||
            CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, face.Surface,
                face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds, clock, Tolerance / 2, default, out lift,
                allowPolynomialTaylor: true, usePolynomialPieces: true);
        await Assert.That(valid).IsTrue();
        await Assert.That(lift).IsLessThanOrEqualTo(Tolerance / 2);
    }

    private static (Brep Body, BrepRecord Record, BrepEdgeId[] Guides) BuildNativeCorner(bool far)
    {
        var frame = Frame3d.Identity.Translate(far ? new(250.3, 120.7, -80.2) : default);
        var box = BrepPrimitives.CreateBox(frame, 35.7, 14.7, 4.3);
        Point3d[] stations = [new(17.85, 14.7, 4.3), new(35.7, 7.35, 4.3), new(35.7, 14.7, 2.15)];
        var first = stations.Select(point => new BrepEdgeRound(Pick(box, frame.ToWorld(point)), FirstRadius)).ToArray();
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(box), first, out var pre, out _, out _))
            throw new InvalidOperationException("The original R0.7 corner must build through the ordinary entry.");
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(pre)) ??
            throw new InvalidOperationException("The original upper corner must survive strict exchange.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        if (!body.CheckBrep(BrepValidationLevel.Full).IsValid || !body.CheckOutwardSolid().IsOutward)
            throw new InvalidOperationException("The original R0.7 corner must remain a valid outward solid.");
        var head = Pick(body, frame.ToWorld(new Point3d(35.7, 3.675, 0)));
        var chain = BrepOperations.FindTangentEdgeChain(record, [head], Math.PI / 90);
        if (chain.Members.Length != 3 || !chain.UndecidedEdges.IsEmpty)
            throw new InvalidOperationException("The native bottom pick must select the two lines and their tangent quarter.");
        return (body, record, chain.Members.ToArray());
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point) is { Edge: { } edge, Distance: var distance } &&
        distance < 1e-10 ? edge : throw new InvalidOperationException("The native station must pick its original edge.");

    private static BrepRecord Exchange(Brep body)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))) ??
            throw new InvalidOperationException("The new lower rim must survive strict exchange.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static TrimRecord ReadTrim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region && !body.GetRegion(region).IsVoid;
}
