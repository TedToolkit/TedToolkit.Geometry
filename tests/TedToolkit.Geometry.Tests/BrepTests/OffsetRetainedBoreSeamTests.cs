// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_a96ce9f_offset_faces::a_top_moved_beside_a_hole_keeps_the_holes_seam.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OffsetRetainedBoreSeamTests
{
    private const double SectionArea = 400 - 9 * Math.PI;
    private const double Epsilon = 1e-8;

    /// <summary>Moves the caps beside the original through bore while retaining each identified seam trim.</summary>
    [Test]
    [Arguments(true, false, true, 1d)]
    [Arguments(false, true, false, 1d)]
    [Arguments(false, true, true, 1d)]
    [Arguments(false, false, true, -1d)]
    public async Task Should_move_holed_prism_caps_and_keep_the_authored_seam(bool nativeStock, bool moveLower,
        bool moveUpper, double distance)
    {
        var source = nativeStock
            ? Brep.Boolean(BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 5),
                BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(10, 10, -1)), 3, 7),
                BrepBooleanOperation.Difference)
            : ProfilePlate();
        var bottom = CapAt(source, 0);
        var top = CapAt(source, 5);
        BrepFaceId[] picks = moveLower && moveUpper ? [top, bottom] : moveLower ? [bottom] : [top];
        var seam = Enumerable.Range(0, source.Edges.Length).Select(index => new BrepEdgeId(index))
            .Single(id => IsSeam(source, id));
        var expectedBottom = moveLower ? -distance : 0;
        var expectedTop = moveUpper ? 5 + distance : 5;

        var moved = source.OffsetFaces(picks, distance);

        await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(moved.IsManifoldSolid).IsTrue();
        await Assert.That((moved.Faces.Length, moved.Edges.Length, moved.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(moved.GetVolume(1e-7)).IsEqualTo(SectionArea * (expectedTop - expectedBottom)).Within(1e-6);
        await Assert.That(source.GetVolume(1e-7)).IsEqualTo(5 * SectionArea).Within(1e-6);
        await Assert.That(CapAt(moved, expectedBottom)).IsEqualTo(bottom);
        await Assert.That(CapAt(moved, expectedTop)).IsEqualTo(top);
        if (!moveLower || !moveUpper)
        {
            var fixedCap = moveLower ? top : bottom;
            await Assert.That(ReferenceEquals(moved.GetFace(fixedCap), source.GetFace(fixedCap))).IsTrue();
            var loops = source.GetFace(fixedCap).Loops.ToArray();
            foreach (var loop in loops)
            foreach (var use in source.GetLoop(loop).Edges.ToArray())
            {
                var before = source.GetEdge(use.Edge);
                var after = moved.GetEdge(use.Edge);
                await Assert.That(ReferenceEquals(before.Curve, after.Curve)).IsTrue();
                await Assert.That(moved.GetVertex(after.StartVertex!.Value)).IsEqualTo(source.GetVertex(before.StartVertex!.Value));
                await Assert.That(moved.GetVertex(after.EndVertex!.Value)).IsEqualTo(source.GetVertex(before.EndVertex!.Value));
            }
        }

        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var before = source.GetEdge(id);
            var after = moved.GetEdge(id);
            await Assert.That(after.Interval).IsEqualTo(before.Interval);
            await Assert.That(after.StartVertex).IsEqualTo(before.StartVertex);
            await Assert.That(after.EndVertex).IsEqualTo(before.EndVertex);
            await Assert.That(moved.GetRadialEdgeUses(id).SequenceEqual(source.GetRadialEdgeUses(id))).IsTrue();
        }

        var occurrences = moved.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(occurrences[0].IsUpper).IsNotEqualTo(occurrences[1].IsUpper);
        var oldSeam = source.GetEdge(seam);
        var newSeam = moved.GetEdge(seam);
        var seamStations = new[]
        {
            moved.GetVertex(newSeam.StartVertex!.Value).Point.Z, moved.GetVertex(newSeam.EndVertex!.Value).Point.Z
        };
        await Assert.That(seamStations.Min()).IsEqualTo(expectedBottom).Within(Epsilon);
        await Assert.That(seamStations.Max()).IsEqualTo(expectedTop).Within(Epsilon);
        var seamMid = newSeam.Curve.Evaluate(newSeam.Interval.Evaluate(.5));
        await Assert.That(seamMid.X).IsEqualTo(13).Within(Epsilon);
        await Assert.That(seamMid.Y).IsEqualTo(10).Within(Epsilon);
        await Assert.That(oldSeam.Curve.Evaluate(oldSeam.Interval.Evaluate(.5)).Z).IsEqualTo(2.5).Within(Epsilon);

        var left = ReadUse(moved, occurrences[0]);
        var right = ReadUse(moved, occurrences[1]);
        var leftUv = moved.EvaluateParameterCurve(left, .5);
        var rightUv = moved.EvaluateParameterCurve(right, .5);
        await Assert.That(leftUv.DistanceTo(rightUv)).IsEqualTo(6 * Math.PI).Within(Epsilon);
        var boreFace = occurrences[0].Face;
        var beforeWall = source.GetFace(boreFace);
        var afterWall = moved.GetFace(boreFace);
        var beforeUses = source.GetLoop(beforeWall.Loops[0]).Edges.ToArray();
        var afterUses = moved.GetLoop(afterWall.Loops[0]).Edges.ToArray();
        await Assert.That(afterUses.Length).IsEqualTo(4);
        for (var i = 0; i < afterUses.Length; i++)
        {
            var use = afterUses[i];
            await Assert.That(ReferenceEquals(use.ParameterCurve, beforeUses[i].ParameterCurve)).IsTrue();
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var uv = moved.EvaluateParameterCurve(use, fraction);
                var point = moved.EvaluateEdgeUse(use, fraction);
                await Assert.That(afterWall.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(Epsilon);
            }
        }

        if (nativeStock)
        {
            // The Boolean wall retains the cutter's carrier and the seam owns a strict subinterval of its clock.
            var sourceBore = source.GetFace(occurrences[0].Face).Surface;
            var movedBore = moved.GetFace(occurrences[0].Face).Surface;
            await Assert.That(oldSeam.Interval.Min).IsEqualTo(1d / 7).Within(Epsilon);
            await Assert.That(oldSeam.Interval.Max).IsEqualTo(6d / 7).Within(Epsilon);
            await Assert.That(movedBore.DomainU).IsEqualTo(sourceBore.DomainU);
            await Assert.That(movedBore.DomainV).IsEqualTo(sourceBore.DomainV);
            var record = BrepConverter.ToRecord(source);
            var movedRecord = BrepOperations.OffsetFacesWithHistory(record, picks, distance);
            await Assert.That(movedRecord.History.Faces[top.Index].Origins.Single())
                .IsEqualTo(BrepHistoryFaceOrigin.Face(0, top.Index));
            await Assert.That(movedRecord.History.Edges[seam.Index].Origins.Single())
                .IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, seam.Index));
            movedRecord.Body.ValidateTopology(requireMatchingTrimParameters: true);
            var exchanged = BrepConverter.ToKernel(movedRecord.Body, validateTopology: true);
            await Assert.That(exchanged.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(exchanged.GetVolume(1e-7)).IsEqualTo((expectedTop - expectedBottom) * SectionArea).Within(1e-6);
        }
    }

    /// <summary>Rejects simultaneous cap moves that consume the prism and preserves the original snapshot.</summary>
    [Test]
    public async Task Should_refuse_when_the_two_caps_would_meet()
    {
        var source = ProfilePlate();
        var bottom = CapAt(source, 0);
        var top = CapAt(source, 5);
        var vertices = source.Vertices.ToArray();
        var edges = source.Edges.ToArray();
        var faces = source.Faces.ToArray();
        var seam = Enumerable.Range(0, source.Edges.Length).Select(index => new BrepEdgeId(index))
            .Single(id => IsSeam(source, id));
        var before = source.GetRadialEdgeUses(seam).ToArray();

        await Assert.That(() => source.OffsetFaces([top, bottom], -2.5)).Throws<InvalidOperationException>();

        await Assert.That(source.Vertices.SequenceEqual(vertices)).IsTrue();
        await Assert.That(source.Edges.SequenceEqual(edges)).IsTrue();
        await Assert.That(source.Faces.ToArray().SequenceEqual(faces)).IsTrue();
        await Assert.That(source.GetRadialEdgeUses(seam).SequenceEqual(before)).IsTrue();
        await Assert.That(CapAt(source, 0)).IsEqualTo(bottom);
        await Assert.That(CapAt(source, 5)).IsEqualTo(top);
        await Assert.That(source.GetVolume(1e-7)).IsEqualTo(5 * SectionArea).Within(1e-6);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    /// <summary>Refuses to stretch a bore oblique to the selected cap's normal.</summary>
    [Test]
    public async Task Should_refuse_an_axis_oblique_to_the_cap()
    {
        var shear = new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(.125, 0, 1));
        var source = ProfilePlate().Transform(shear);
        var top = CapAt(source, 5);

        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(() => source.OffsetFaces([top], 1)).Throws<NotSupportedException>();
        await Assert.That(source.GetVolume(1e-7)).IsEqualTo(5 * SectionArea).Within(1e-6);
    }

    private static Brep ProfilePlate()
    {
        var outline = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(20, 0)), new ProfileLine(new(20, 0), new(20, 20)),
            new ProfileLine(new(20, 20), new(0, 20)), new ProfileLine(new(0, 20), new(0, 0))
        ]);
        return BrepPrimitives.CreateProfilePrism(
            new(outline, [new([new ProfileArc(new(10, 10), 3, 0, -Math.Tau)])]), Frame3d.Identity, 0, 5);
    }

    private static BrepFaceId CapAt(Brep body, double level)
    {
        return Enumerable.Range(0, body.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
            body.GetFace(id).Loops.Length == 2 && body.GetFace(id).Loops.ToArray().All(loop =>
                body.GetLoop(loop).Edges.ToArray().All(use => AtLevel(use.Edge))));

        bool AtLevel(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return Math.Abs(body.GetVertex(edge.StartVertex!.Value).Point.Z - level) < Epsilon &&
                Math.Abs(body.GetVertex(edge.EndVertex!.Value).Point.Z - level) < Epsilon;
        }
    }

    private static bool IsSeam(Brep body, BrepEdgeId id)
    {
        var occurrences = body.GetRadialEdgeUses(id);
        return occurrences.Length == 2 && occurrences[0].Face == occurrences[1].Face;
    }

    private static BrepEdgeUse ReadUse(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).Edges[use.TrimIndex];
}