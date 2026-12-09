// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two half-torus shells in solidcore-ops/src/offset/tests.rs with the roles from history.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class DrilledHalfTorusShellHistoryTests
{
    /// <summary>Preserves stock topology origins and relates each inset support and opening collar to its source face.</summary>
    [Test]
    [Arguments(37.04998, .8, false, 2)]
    [Arguments(37, .01, true, 3)]
    public async Task Should_report_origin_roles_for_each_drilled_torus_shell(double center, double wall, bool reorder, int collarCount)
    {
        var input = BrepConverter.ToRecordWithRadialUses(BuildStock(center));
        if (reorder)
            input = ReverseFaceStorage(input);
        var original = JsonSerializer.SerializeToUtf8Bytes(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var opening = Find(source, face => face.Loops.Length == 3);
        var torus = Find(source, face => face.Surface is { DegreeU: 2, DegreeV: 2 });
        var drill = Find(source, face => face.SurfaceLabel is CylinderFaceLabel);
        var ceiling = Find(source, face => IsHorizontal(face, 4));

        var result = BrepOperations.ShellWithHistory(input, -wall, [opening]);

        var history = result.History;
        history.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(input.Faces.Length, input.Edges.Length)]);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(JsonSerializer.SerializeToUtf8Bytes(input).SequenceEqual(original)).IsTrue();

        var insetTorus = Find(shell, face => face.SurfaceLabel is TorusFaceLabel label && Math.Abs(label.MinorRadius - (8 - wall)) < 1e-8);
        var insetDrill = Find(shell, face => face.SurfaceLabel is CylinderFaceLabel label && Math.Abs(label.Radius - (.95 + wall)) < 1e-8);
        var insetCeiling = Find(shell, face => IsHorizontal(face, 4 + wall));
        foreach (var (inset, stock) in new[] { (insetTorus, torus), (insetDrill, drill), (insetCeiling, ceiling) })
        {
            var offset = history.Faces[inset.Index];
            await Assert.That(offset.Change).IsEqualTo(BrepHistoryChange.Generated);
            await Assert.That(offset.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Offset(0, stock.Index));

            var kept = Enumerable.Range(0, shell.Faces.Length).Single(i => history.Faces[i].Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, stock.Index)]));
            await Assert.That(history.Faces[kept].Change).IsEqualTo(BrepHistoryChange.Kept);
            var keptSurface = shell.GetFace(new(kept)).Surface;
            var sourceSurface = source.GetFace(stock).Surface;
            await Assert.That(keptSurface.ControlPoints.SequenceEqual(sourceSurface.ControlPoints) &&
                keptSurface.KnotsU.SequenceEqual(sourceSurface.KnotsU) && keptSurface.KnotsV.SequenceEqual(sourceSurface.KnotsV)).IsTrue();
        }

        var collars = Enumerable.Range(0, shell.Faces.Length).Where(i => IsHorizontal(shell.GetFace(new(i)), 0)).ToArray();
        await Assert.That(collars.Length).IsEqualTo(collarCount);
        await Assert.That(shell.Faces.Length).IsEqualTo(6 + collarCount);
        foreach (var i in collars)
        {
            await Assert.That(history.Faces[i].Change).IsEqualTo(BrepHistoryChange.Split);
            await Assert.That(history.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, opening.Index));
        }

        var innerRing = source.GetFace(opening).Loops.ToArray().SelectMany(loop => source.GetLoop(loop).Edges.ToArray())
            .Select(use => use.Edge).Single(id =>
            {
                var edge = source.GetEdge(id);
                var point = edge.Curve.Evaluate(edge.Interval.Midpoint);
                return edge.StartVertex == edge.EndVertex && Math.Abs(double.Hypot(point.X, point.Y) - 22) < 1e-8;
            });
        var copied = new List<int>();
        var insetInner = new List<BrepEdgeId>();
        for (var i = 0; i < shell.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var entry = history.Edges[i];
            var incident = shell.GetRadialEdgeUses(id).ToArray().Select(use => use.Face.Index).Distinct().Order();
            await Assert.That(entry.Faces.SequenceEqual(incident)).IsTrue();
            if (entry.Origins.IsEmpty)
                continue;
            if (entry.Origins.Single() is not BrepHistoryEdgeOrigin.Edge { OperandIndex: 0 } origin)
                throw new InvalidOperationException("Expected a stock edge origin.");
            var old = source.GetEdge(new(origin.EdgeIndex));
            var current = shell.GetEdge(id);
            var stations = new[] { old.Interval.Min, old.Interval.Midpoint, old.Interval.Max };
            if (current.Interval == old.Interval && stations.All(parameter =>
                    current.Curve.Evaluate(parameter).OffsetFrom(old.Curve.Evaluate(parameter)).Length < 1e-10))
                copied.Add(origin.EdgeIndex);
            else if (origin.EdgeIndex == innerRing.Index)
                insetInner.Add(id);
        }
        await Assert.That(copied.Order().SequenceEqual(Enumerable.Range(0, source.Edges.Length))).IsTrue();
        var insetInnerEdge = shell.GetEdge(insetInner.Single());
        await Assert.That(insetInnerEdge.StartVertex == insetInnerEdge.EndVertex).IsTrue();
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var point = insetInnerEdge.Curve.Evaluate(insetInnerEdge.Interval.Evaluate(fraction));
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(22 + wall).Within(1e-8);
            await Assert.That(point.Z).IsEqualTo(0).Within(1e-8);
        }
        var insetIntersections = history.Edges.Where(edge => edge.Faces.Contains(insetTorus.Index) &&
            edge.Faces.Contains(insetDrill.Index)).ToArray();
        await Assert.That(insetIntersections.Length).IsGreaterThan(0);
        await Assert.That(insetIntersections.All(edge => edge.Origins.IsEmpty)).IsTrue();
    }

    private static BrepFaceId Find(Brep body, Func<BrepFace, bool> match) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(i => match(body.GetFace(new(i)))));

    private static bool IsHorizontal(BrepFace face, double height) =>
        face.Surface.ControlPoints.ToArray().All(point => Math.Abs(point.Z - height) < 1e-8);

    private static BrepRecord ReverseFaceStorage(BrepRecord record) => record with
    {
        Faces = [.. record.Faces.Reverse()],
        Edges = [.. record.Edges.Select(edge => edge with
        {
            Uses = [.. edge.Uses!.Value.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
        })],
        Shells = [.. record.Shells.Select(shell => shell with
        {
            Faces = [.. shell.Faces.Select(use => use with { Face = record.Faces.Length - 1 - use.Face })],
        })],
    };

    private static Brep BuildStock(double center)
    {
        if (!Frame3d.TryCreateOrthonormal(new(30, 0, 0), new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The torus meridian frame cannot be created.");
        var arc = new CircularArc3d(new(meridian, 8), 0, Math.PI).ToBSplineCurve();
        var radial = new LineSegment3d(arc.Evaluate(arc.DomainEnd), arc.Evaluate(arc.DomainStart)).ToBSplineCurve();
        var half = BrepPrimitives.CreateRotationalSweep([arc, radial], default, new(0, 0, 1), 360);
        var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(center, 0, 0)), .95, 4);
        return Brep.Boolean(half, drill, BrepBooleanOperation.Difference);
    }
}
