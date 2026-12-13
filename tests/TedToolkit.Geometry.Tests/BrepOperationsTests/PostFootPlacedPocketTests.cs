// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the distant level and ramped pockets from solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootPlacedPocketTests
{
    private const double Width = 4.2;
    private const double Tolerance = 5e-7;
    private static readonly Transform3d Rotation = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 6);

    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, false, true)]
    [Arguments(false, true, false)]
    [Arguments(false, true, true)]
    [Arguments(true, false, false)]
    [Arguments(true, false, true)]
    [Arguments(true, true, false)]
    [Arguments(true, true, true)]
    public async Task Should_keep_the_original_remote_pockets_while_blending_the_placed_post(bool ramp, bool chamfer, bool reverse)
    {
        var (record, stock, first, second) = ReadStock(ramp, crossing: false);
        var snapshot = JsonSerializer.Serialize(record);
        var line = reverse ? new[] { second, first } : [first, second];
        await CheckSolid(stock);
        await Assert.That(stock.TryPreparePostFootSeparateEnds(new(line[0], Width), new(line[1], Width), Tolerance,
            default, out var sections)).IsTrue();
        if (sections is null)
            throw new InvalidOperationException("The retained opening owners and selected rails must certify.");
        await Assert.That(stock.TryCertifyPostFootPlacedEndCorridor(sections, Tolerance, default, out _)).IsTrue();
        var (accepted, published, added) = Run(record, line, chamfer);
        await Assert.That(accepted).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The geometric clearance must survive ordinary portable selection.");
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("A successful placed blend must be portable.");
        BrepConverter.ValidateRecord(exchanged);
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await CheckSolid(result);
        var counts = ramp ? (20, 52, 34, 22) : (25, 64, 42, 28);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo(counts);
        await Assert.That(added.SequenceEqual([new BrepFaceId(stock.Faces.Length), new BrepFaceId(stock.Faces.Length + 1)])).IsTrue();
        foreach (var id in added)
        {
            var face = result.GetFace(id);
            await Assert.That(chamfer ? face.Plane is not null && face.SurfaceLabel is null :
                face.SurfaceLabel is CylinderFaceLabel { Radius: Width }).IsTrue();
            var boundary = result.GetFaceEdgeIds(id);
            await Assert.That(boundary.Length).IsEqualTo(4);
            foreach (var edge in boundary)
                await Assert.That(result.TryBoundEdgeTrimGap(edge, Tolerance, out _)).IsTrue();
        }
        var expected = (ramp ? 12870d : 12838d) + 20 * (chamfer ? .5 : 1 - Math.PI / 4) * Width * Width;
        await Assert.That(Math.Abs(result.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);

        var sites = ramp ? new[] { (X: 32.5, Y: 32d, Z: 3.5) } : [(30d, 32d, 3d), (40.5, 39.5, 3d)];
        foreach (var (x, y, z) in sites)
        {
            await Assert.That(IsMaterial(result, new(x, y, 1))).IsTrue();
            await Assert.That(IsMaterial(result, new(x, y, z))).IsFalse();
        }
        foreach (var point in new[] { new Point3d(10.525, 5, 4.525), new(5, 10.525, 4.525) })
        {
            await Assert.That(IsMaterial(stock, point)).IsFalse();
            await Assert.That(IsMaterial(result, point)).IsTrue();
        }

        var remoteFaces = 0;
        var remoteLoops = 0;
        var remoteEdges = new HashSet<int>();
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var old = record.Faces[i];
            var held = exchanged.Faces[i];
            var count = 0;
            foreach (var loopId in old.Loops)
            {
                var loop = record.Loops[loopId];
                if (!loop.Trims.All(trim => trim.Edge is { } edge && IsRemote(stock, new(edge))))
                    continue;
                count++;
                remoteLoops++;
                await Assert.That(held.Loops.Contains(loopId)).IsTrue();
                await Assert.That(JsonSerializer.Serialize(exchanged.Loops[loopId])).IsEqualTo(JsonSerializer.Serialize(loop));
                foreach (var trim in loop.Trims)
                    remoteEdges.Add(trim.Edge!.Value);
            }
            if (count == old.Loops.Length)
            {
                remoteFaces++;
                await Assert.That(JsonSerializer.Serialize(held)).IsEqualTo(JsonSerializer.Serialize(old));
            }
        }
        await Assert.That((remoteFaces, remoteLoops)).IsEqualTo(ramp ? (5, 6) : (10, 12));
        foreach (var i in remoteEdges)
        {
            await Assert.That(JsonSerializer.Serialize(exchanged.Edges[i])).IsEqualTo(JsonSerializer.Serialize(record.Edges[i]));
            await Assert.That(result.TryBoundEdgeTrimGap(new(i), Tolerance, out _)).IsTrue();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_occupied_placed_sweep_with_its_original_selected_rails(bool ramp)
    {
        var (record, body, first, second) = ReadStock(ramp, crossing: true);
        var snapshot = JsonSerializer.Serialize(record);
        await CheckSolid(body);
        await Assert.That(IsMaterial(body, new(12, 5, 1))).IsTrue();
        await Assert.That(IsMaterial(body, new(12, 5, 3.5))).IsFalse();
        foreach (var selection in new[] { new[] { first, second }, new[] { second, first } })
        {
            await Assert.That(body.TryPreparePostFootSeparateEnds(new(selection[0], Width), new(selection[1], Width), Tolerance,
                default, out var sections)).IsTrue();
            if (sections is null)
                throw new InvalidOperationException("A pocket in the occupied band must keep both selected rails intact.");
            await Assert.That(body.TryCertifyPostFootPlacedEndCorridor(sections, Tolerance, default, out _)).IsFalse();
            foreach (var chamfer in new[] { false, true })
            {
                var (accepted, result, added) = Run(record, selection, chamfer);
                await Assert.That(accepted).IsFalse();
                await Assert.That(result).IsNull();
                await Assert.That(added).IsEmpty();
                await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
            }
        }
    }

    private static (bool Accepted, BrepRecord? Body, BrepFaceId[] Faces) Run(BrepRecord input, BrepEdgeId[] picks, bool chamfer)
    {
        if (chamfer)
        {
            var accepted = BrepOperations.TryBlendRunOut(input, picks, BrepBlendRunOutKind.Chamfer, [Width, Width], out var body, out var faces);
            return (accepted, body, faces.ToArray());
        }
        var success = BrepOperations.TryRoundSelectedEdges(input, Array.ConvertAll(picks, id => new BrepEdgeRound(id, Width)),
            out var result, out var added);
        return (success, result, added.ToArray());
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId First, BrepEdgeId Second) ReadStock(bool ramp, bool crossing)
    {
        var union = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var raw = Cut(union, Box(new(10, 10, -1), 5, 5, 6));
        if (ramp)
            raw = Cut(raw, crossing ? Ramp(10.8, 4, 2) : Ramp(30, 30, 5));
        else if (crossing)
            raw = Cut(raw, Box(new(10.8, 4, 2), 2, 4, 3));
        else
            raw = Cut(Cut(raw, Box(new(28, 30, 2), 4, 4, 3)), Box(new(39, 37, 2), 3, 5, 3));
        var record = BrepConverter.ToRecordWithRadialUses(raw.Transform(Rotation));
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var model = BrepConverter.ToKernel(record, validateTopology: true);
        return (record, model, Pick(new(10, 5, 4)), Pick(new(5, 10, 4)));

        BrepEdgeId Pick(Point3d point) => model.ClosestEdgeTo(Rotation.Transform(point))?.Edge ??
            throw new InvalidOperationException("The original placed guide must remain selectable.");
    }

    private static Brep Box(Vector3d origin, double x, double y, double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);

    private static Brep Cut(Brep body, Brep cutter) => Brep.Boolean(body, cutter, BrepBooleanOperation.Difference);

    private static Brep Ramp(double x, double y, double width)
    {
        var a = new Point3d(x, y, 2);
        var b = new Point3d(x + width, y, 3);
        var c = new Point3d(x + width, y, 5);
        var d = new Point3d(x, y, 5);
        return BrepPrimitives.CreateExtrusion([new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)],
            new(0, 1, 0), 4);
    }

    private static bool IsRemote(Brep body, BrepEdgeId id)
    {
        var edge = body.GetEdge(id);
        return edge is { StartVertex: { } a, EndVertex: { } b } && Far(body.GetVertex(a).Point) && Far(body.GetVertex(b).Point);

        static bool Far(Point3d p)
        {
            var (s, c) = Math.SinCos(Math.PI / 6);
            return p.X * c + p.Y * s > 25 && -p.X * s + p.Y * c > 25;
        }
    }

    private static bool IsMaterial(Brep body, Point3d point) => body.ClassifyPoint(Rotation.Transform(point), includeBoundary: false).Region is { } id
        ? !body.GetRegion(id).IsVoid : throw new InvalidOperationException("The pocket witness must classify away from the boundary.");

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }
}
