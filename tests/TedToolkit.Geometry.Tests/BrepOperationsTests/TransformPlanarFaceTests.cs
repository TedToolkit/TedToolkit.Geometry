// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the transform_face controls in solidcore-ops/src/offset/tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TransformPlanarFaceTests
{
    private const double CoordinateTolerance = 1e-10;

    /// <summary>Tilts the selected roof on reordered stock and links every held support and edge to its source.</summary>
    [Test]
    public async Task Should_tilt_the_roof_and_keep_the_other_supports()
    {
        var input = RotateFaceOrder(Box());
        var roof = Top(BrepConverter.ToKernel(input, validateTopology: true));
        var result = BrepOperations.TransformPlanarFaceWithHistory(input, roof, new(0, 0, 2), new(0, 0, 10),
            new(1, 0, 0), Math.PI / 4);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var moved = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(moved.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(moved.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((moved.Faces.Length, moved.Edges.Length, moved.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(moved.GetVolume()).IsEqualTo(1700d).Within(1e-7);

        var placed = moved.Vertices.ToArray().Select(vertex => vertex.Point).ToArray();
        foreach (var x in new[] { 0d, 10d })
        foreach (var y in new[] { 0d, 10d })
        {
            await Assert.That(placed.Any(p => p == new Point3d(x, y, 0))).IsTrue();
            var corner = new Point3d(x, y, 12 + y);
            await Assert.That(placed.Any(p => p.OffsetFrom(corner).Length <= CoordinateTolerance)).IsTrue();
        }

        var faces = result.History.Faces;
        var sourceIds = faces.Select(history => history.Origins.Single().Index).ToArray();
        await Assert.That(sourceIds.Order().SequenceEqual(Enumerable.Range(0, input.Faces.Length))).IsTrue();
        for (var i = 0; i < faces.Length; i++)
        {
            var sourceIndex = sourceIds[i];
            await Assert.That(faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, sourceIndex));
            if (sourceIndex == roof.Index)
            {
                await Assert.That(faces[i].Change).IsEqualTo(BrepHistoryChange.Modified);
                var points = moved.GetFace(new(i)).Surface.ControlPoints.ToArray();
                await Assert.That(points.All(point => Math.Abs(point.Z - point.Y - 12) <= CoordinateTolerance)).IsTrue();
            }
            else
            {
                await Assert.That(faces[i].Change).IsEqualTo(BrepHistoryChange.Kept);
                await Assert.That(result.Body.Faces[i].Plane).IsEqualTo(input.Faces[sourceIndex].Plane);
            }
            await Assert.That(result.Body.Faces[i].MassAttribute).IsEqualTo(input.Faces[sourceIndex].MassAttribute);
        }

        var edges = result.History.Edges;
        var edgeIds = edges.Select(edge => ((BrepHistoryEdgeOrigin.Edge)edge.Origins.Single()).EdgeIndex).ToArray();
        await Assert.That(edgeIds.Order().SequenceEqual(Enumerable.Range(0, input.Edges.Length))).IsTrue();
        for (var i = 0; i < edges.Length; i++)
        {
            var adjacent = input.Edges[edgeIds[i]].Uses!.Value.Select(use => use.Face).Distinct().Order();
            await Assert.That(edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, edgeIds[i]));
            await Assert.That(edges[i].Faces.Select(index => sourceIds[index]).Order().SequenceEqual(adjacent)).IsTrue();
        }
    }

    /// <summary>Retains the original record and identity history for exact motions within the selected plane.</summary>
    [Test]
    [Arguments(0d, 0d, 0d)]
    [Arguments(2d, -4d, 0d)]
    [Arguments(0d, 0d, Math.PI / 4)]
    [Arguments(0d, 0d, 1e-18)]
    public async Task Should_keep_invariant_support_and_exact_identity_history(double x, double y, double angle)
    {
        var input = Box();
        var roof = Top(BrepConverter.ToKernel(input));
        var result = BrepOperations.TransformPlanarFaceWithHistory(input, roof, new(x, y, 0), new(4, 5, 10),
            new(0, 0, 1), angle);
        await Assert.That(ReferenceEquals(result.Body, input)).IsTrue();
        for (var i = 0; i < result.History.Faces.Length; i++)
        {
            var history = result.History.Faces[i];
            await Assert.That(history.Change).IsEqualTo(BrepHistoryChange.Kept);
            await Assert.That(history.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, i));
        }
        for (var i = 0; i < result.History.Edges.Length; i++)
            await Assert.That(result.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
    }

    /// <summary>Recognizes an exact tangent displacement on a stored oblique plane.</summary>
    [Test]
    public async Task Should_keep_an_oblique_support_when_slid_along_its_stored_tangent()
    {
        Point3d a = new(1000, 0, 0);
        Point3d b = new(1010, 10, 0);
        Point3d c = new(1000, 10, 0);
        ICurve3d[] profile = [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, a)];
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateExtrusion(profile, new(0, 0, 1), 10));
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var index = Enumerable.Range(0, stock.Faces.Length).Single(i => stock.GetFace(new(i)).Surface.ControlPoints.ToArray()
            .All(point => Math.Abs(point.X - point.Y - 1000) <= CoordinateTolerance));
        var face = stock.GetFace(new(index));
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)!;
        var u = plane.AxisU.Scale(.125);
        var result = BrepOperations.TransformPlanarFace(input, new(index), new(u.X, u.Y, u.Z), new(1000, 0, 0),
            new(0, 0, 1), 0);
        await Assert.That(ReferenceEquals(result, input)).IsTrue();
    }

    /// <summary>Refuses a move that crosses the opposite support and leaves the source untouched.</summary>
    [Test]
    public async Task Should_refuse_an_inverted_cell()
    {
        var input = Box();
        var source = BrepConverter.ToKernel(input);
        var roof = Top(source);
        await Assert.That(() => BrepOperations.TransformPlanarFace(input, roof, new(0, 0, -11), default,
            new(0, 0, 1), 0)).Throws<InvalidOperationException>();
        await Assert.That(BrepConverter.ToKernel(input, validateTopology: true).GetVolume()).IsEqualTo(1000d).Within(1e-8);
        await Assert.That(Top(BrepConverter.ToKernel(input))).IsEqualTo(roof);
    }

    /// <summary>Refuses an unresolved out-of-plane spin whose transformed plane rounds to the original support.</summary>
    [Test]
    public async Task Should_refuse_a_noninvariant_spin_below_transform_resolution()
    {
        var input = Box();
        var roof = Top(BrepConverter.ToKernel(input));
        await Assert.That(() => BrepOperations.TransformPlanarFace(input, roof, default, default,
            new(1e-307, 0, 1), 1e-18)).Throws<ArithmeticException>();
    }

    /// <summary>Validates the face and rotation direction even when the requested motion is zero.</summary>
    [Test]
    public async Task Should_validate_identity_motion_inputs()
    {
        var input = Box();
        await Assert.That(() => BrepOperations.TransformPlanarFace(input, new(input.Faces.Length), default, default,
            new(0, 0, 1), 0)).Throws<ArgumentOutOfRangeException>();
        var roof = Top(BrepConverter.ToKernel(input));
        var invalid = await Assert.That(() => BrepOperations.TransformPlanarFace(input, roof, default, default, default, 0))
            .Throws<ArgumentException>();
        await Assert.That(invalid?.ParamName).IsEqualTo("axis");
    }

    private static BrepRecord Box()
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        return stock with { Faces = [.. stock.Faces.Select((face, i) => face with { MassAttribute = new(i + 2, .1) })] };
    }

    private static BrepFaceId Top(Brep body) => new(Enumerable.Range(0, body.Faces.Length).Single(i =>
        body.GetFace(new(i)).Surface.ControlPoints.ToArray().All(point => Math.Abs(point.Z - 10) <= CoordinateTolerance)));

    private static BrepRecord RotateFaceOrder(BrepRecord record) => record with
    {
        Faces = [.. record.Faces.Skip(1), record.Faces[0]],
        Edges = [.. record.Edges.Select(edge => edge with
        {
            Uses = [.. edge.Uses!.Value.Select(use => use with { Face = FaceSlot(use.Face, record.Faces.Length) })],
        })],
        Shells = [.. record.Shells.Select(shell => shell with
        {
            Faces = [.. shell.Faces.Select(use => use with { Face = FaceSlot(use.Face, record.Faces.Length) })],
        })],
    };

    private static int FaceSlot(int face, int count) => (face + count - 1) % count;
}
