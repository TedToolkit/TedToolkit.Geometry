using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class SlantedConicShellHistoryTests
{
    private const double Tolerance = 2e-5;
    private const double Tilt = 20 * Math.PI / 180;

    [Test]
    [Arguments(-1d, false)]
    [Arguments(-1d, true)]
    [Arguments(1d, false)]
    [Arguments(1d, true)]
    public async Task Should_map_each_slanted_shell_support_and_seam_to_its_operand_role(double thickness, bool movedAndReordered)
    {
        // Managed construction of the slanted-rim solidcore-ops/src/offset/tests.rs fixture.
        // Face and edge expectations follow the copy roles in solidcore-ops/src/history.rs::read.
        var placement = movedAndReordered
            ? Transform3d.Identity.Rotate(new(1, 2, 3), .23).Translate(new(7, -6, 9))
            : Transform3d.Identity;
        if (!placement.TryInvert(out var inverse))
            throw new InvalidOperationException("The history test needs an invertible placement.");
        var original = CreateRoundedCell().Transform(placement);
        var canonical = BrepConverter.ToRecordWithRadialUses(original);
        var input = movedAndReordered ? ReverseFaceAndEdgeStorage(canonical) : canonical;
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var (sourceFaces, sourceEdges) = ReadRoles(source, inverse, radius: 10, bottom: 0, capShift: 0, round: 2);
        if (movedAndReordered)
        {
            var (originalFaces, originalEdges) = ReadRoles(original, inverse, radius: 10, bottom: 0, capShift: 0, round: 2);
            await Assert.That(sourceFaces.Select(id => id.Index).SequenceEqual(originalFaces.Select(id => input.Faces.Length - 1 - id.Index))).IsTrue();
            await Assert.That(sourceEdges.Select(id => id.Index).SequenceEqual(originalEdges.Select(id => input.Edges.Length - 1 - id.Index))).IsTrue();
            await Assert.That(sourceFaces.SequenceEqual(originalFaces)).IsFalse();
            await Assert.That(sourceEdges.SequenceEqual(originalEdges)).IsFalse();
        }

        var before = JsonSerializer.SerializeToUtf8Bytes(input);
        var result = BrepOperations.ShellWithHistory(input, thickness, tolerance: Tolerance);
        result.History.ValidateCounts(new(8, 10), [new(4, 5)]);
        var plain = BrepOperations.Shell(input, thickness, tolerance: Tolerance);
        await Assert.That(JsonSerializer.SerializeToUtf8Bytes(result.Body).SequenceEqual(JsonSerializer.SerializeToUtf8Bytes(plain)))
            .IsTrue();
        await Assert.That(JsonSerializer.SerializeToUtf8Bytes(input).SequenceEqual(before)).IsTrue();
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((8, 10, 6));

        var outerDistance = Math.Max(thickness, 0);
        var innerDistance = Math.Min(thickness, 0);
        var (outerFaces, outerEdges) = ReadDisplacedRoles(outerDistance);
        var (innerFaces, innerEdges) = ReadDisplacedRoles(innerDistance);
        var (keptFaces, offsetFaces) = thickness > 0 ? (innerFaces, outerFaces) : (outerFaces, innerFaces);
        for (var i = 0; i < sourceFaces.Length; i++)
        {
            var kept = result.History.Faces[keptFaces[i].Index];
            var offset = result.History.Faces[offsetFaces[i].Index];
            await Assert.That(kept.Change).IsEqualTo(BrepHistoryChange.Kept);
            await Assert.That(kept.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, sourceFaces[i].Index));
            await Assert.That(offset.Change).IsEqualTo(BrepHistoryChange.Generated);
            await Assert.That(offset.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Offset(0, sourceFaces[i].Index));
        }
        for (var i = 0; i < sourceEdges.Length; i++)
        {
            var expected = new BrepHistoryEdgeOrigin.Edge(0, sourceEdges[i].Index);
            await Assert.That(result.History.Edges[outerEdges[i].Index].Origins.Single()).IsEqualTo(expected);
            await Assert.That(result.History.Edges[innerEdges[i].Index].Origins.Single()).IsEqualTo(expected);
            await Assert.That(result.History.Edges.Count(edge => edge.Origins.Contains(expected))).IsEqualTo(2);
            foreach (var edge in new[] { outerEdges[i], innerEdges[i] })
            {
                var radial = shell.GetRadialEdgeUses(edge).ToArray();
                await Assert.That(result.History.Edges[edge.Index].Faces.SequenceEqual(radial.Select(use => use.Face.Index).Distinct().Order())).IsTrue();
            }
        }

        var outerLeader = ((ExactRoundFaceLabel)shell.GetFace(outerFaces[3]).SurfaceLabel!).Leader!;
        var innerLeader = ((ExactRoundFaceLabel)shell.GetFace(innerFaces[3]).SurfaceLabel!).Leader!;
        var center = outerLeader.Evaluate(outerLeader.DomainStart);
        await Assert.That(center.OffsetFrom(innerLeader.Evaluate(innerLeader.DomainStart)).Length).IsLessThan(1e-8);
        var outerSection = shell.GetEdge(outerEdges[4]);
        var innerSection = shell.GetEdge(innerEdges[4]);
        var sectionRatio = (2 + innerDistance) / (2 + outerDistance);
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var outerPoint = outerSection.Curve.Evaluate(outerSection.Interval.Evaluate(fraction));
            var innerPoint = innerSection.Curve.Evaluate(innerSection.Interval.Evaluate(fraction));
            await Assert.That(innerPoint.OffsetFrom(center.Along(outerPoint.OffsetFrom(center), sectionRatio)).Length).IsLessThan(1e-8);
        }
        foreach (var (seam, radius) in new[] { (outerEdges[3], 10 + outerDistance), (innerEdges[3], 10 + innerDistance) })
        {
            var edge = shell.GetEdge(seam);
            var local = inverse.Transform(edge.Curve.Evaluate(edge.Interval.Midpoint));
            await Assert.That(local.X).IsEqualTo(radius).Within(1e-8);
            await Assert.That(local.Y).IsEqualTo(0d).Within(1e-8);
        }

        (BrepFaceId[] Faces, BrepEdgeId[] Edges) ReadDisplacedRoles(double distance) =>
            ReadRoles(shell, inverse, radius: 10 + distance, bottom: -distance, capShift: distance, round: 2 + distance);
    }

    private static (BrepFaceId[] Faces, BrepEdgeId[] Edges) ReadRoles(Brep body, Transform3d inverse, double radius,
        double bottom, double capShift, double round)
    {
        var top = new Point3d(0, 0, 25);
        var capNormal = new Vector3d(0, -Math.Sin(Tilt), Math.Cos(Tilt));
        var wallId = Find(face => face.NurbsForm.TryRecognizeAnalyticSupport(0, out var support) && support.IsCertified &&
            support.Support is CylinderSurface3d cylinder && Math.Abs(cylinder.Radius - radius) < 1e-8);
        var bottomId = Find(face => Caps(face, local => Math.Abs(local.Z - bottom) < 1e-8));
        var capId = Find(face => Caps(face, local => Math.Abs(local.GetSignedProjection(top, capNormal) - capShift) < 1e-8));
        var roundId = Find(face => face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Conic } blend &&
            Math.Abs(blend.Radius - round) < 1e-8);
        return ([wallId, bottomId, capId, roundId],
            [Between(bottomId, wallId), Between(wallId, roundId), Between(capId, roundId), Between(wallId, wallId), Between(roundId, roundId)]);

        bool Caps(BrepFace face, Func<Point3d, bool> onPlane) => face.NurbsForm.ControlPoints.ToArray().Select(point => inverse.Transform(point)).All(onPlane);

        BrepFaceId Find(Func<BrepFace, bool> match) => new(Enumerable.Range(0, body.Faces.Length).Single(i => match(body.GetFace(new(i)))));

        BrepEdgeId Between(BrepFaceId a, BrepFaceId b) => new(Enumerable.Range(0, body.Edges.Length).Single(i =>
        {
            var uses = body.GetRadialEdgeUses(new(i));
            return uses.Length == 2 && (uses[0].Face == a && uses[1].Face == b || uses[0].Face == b && uses[1].Face == a);
        }));
    }

    private static BrepRecord ReverseFaceAndEdgeStorage(BrepRecord record) => record with
    {
        Faces = [..record.Faces.Reverse()],
        Edges = [..record.Edges.Reverse().Select(edge => edge with
        {
            Uses = [..edge.Uses!.Value.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
        })],
        Loops = [..record.Loops.Select(loop => loop with
        {
            Trims = [..loop.Trims.Select(trim => trim with
            {
                Edge = trim.Edge is int id ? record.Edges.Length - 1 - id : null,
            })],
        })],
        Shells = [..record.Shells.Select(shell => shell with
        {
            Faces = [..shell.Faces.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
            WireEdges = [..shell.WireEdges.Select(id => record.Edges.Length - 1 - id)],
        })],
    };

    private static Brep CreateRoundedCell()
    {
        var sharp = BrepPrimitives.CreateConeWithEllipticEnds(Frame3d.Identity, 10, 10, 25, default, new(0, 20));
        var rim = Enumerable.Range(0, sharp.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = sharp.GetEdge(id);
            return edge.StartVertex is { } vertex && edge.EndVertex == vertex &&
                Math.Abs(sharp.GetVertex(vertex).Point.Z - 25) < 1e-8;
        });
        if (!ExactRoundBuilder.TryInsertExactConicRim(sharp, [rim], 2, out var result, Tolerance))
            throw new InvalidOperationException("The history test stock must admit its labeled round.");
        return result;
    }
}
