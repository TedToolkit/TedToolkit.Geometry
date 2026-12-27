// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/face_cvs.rs::wavy_wall, field_at, face_point_at,
// an_offset_field_bulges_a_spline_wall_in_place_and_leaves_its_edges and
// an_offset_field_that_moves_a_side_takes_the_face_across_it_along.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ClosedWallOffsetParityTests
{
    private static readonly double[] Samples = [0, .1, .3, .5, .62, .9, 1];

    [Test]
    public async Task Should_bulge_the_closed_wall_on_the_independent_bicubic_field_without_moving_any_edge()
    {
        var (input, wall, _, _) = WavyWall();
        var original = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input);
        var basis = source.GetFaceControlSurface(wall);
        double[] knots = [0, 0, 0, 0, .25, .5, .75, 1, 1, 1, 1];
        var offsets = new Vector3d[49];
        for (var i = 2; i <= 4; i++)
            for (var j = 2; j <= 4; j++)
                offsets[i * 7 + j] = new(0, -.4, .1);
        var field = new SplineOffsetField(3, 3, knots, knots, offsets);
        await Assert.That(field.IsOnNet(basis)).IsFalse();
        var output = BrepOperations.ApplyFaceOffsetField(input, wall, field);
        var after = BrepConverter.ToKernel(output);
        var surface = after.GetFaceControlSurface(wall);
        await Assert.That(surface.ControlPointCountU).IsEqualTo(7);
        await Assert.That(surface.ControlPointCountV).IsEqualTo(7);
        await Assert.That(surface.DegreeU).IsEqualTo(3);
        await Assert.That(surface.DegreeV).IsEqualTo(3);
        await Assert.That(JsonSerializer.Serialize(output.Edges)).IsEqualTo(JsonSerializer.Serialize(input.Edges));
        for (var i = 0; i < input.Faces.Length; i++)
            if (i != wall.Index)
                await SameFace(input, output, i);
        var peak = await CheckSamples(basis, surface, field);
        await Assert.That(peak).IsGreaterThan(.1);
        // At the centre all active basis functions belong to rows 2..4.
        await Assert.That(peak).IsEqualTo(.4).Within(1e-12);
        await CheckSolid(source, after);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
    }

    [Test]
    public async Task Should_take_the_crest_trim_along_in_the_cap_plane_and_keep_the_back_and_lower_cap()
    {
        var (input, wall, top, bottom) = WavyWall();
        var original = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input);
        var basis = source.GetFaceControlSurface(wall);
        var rows = basis.ControlPointCountU;
        var cols = basis.ControlPointCountV;
        var controls = basis.ControlPoints.ToArray();
        var topRow = Enumerable.Range(0, cols).All(j => Math.Abs(controls[(rows - 1) * cols + j].Z - 2) < 1e-9);
        var topCol = Enumerable.Range(0, rows).All(i => Math.Abs(controls[i * cols + cols - 1].Z - 2) < 1e-9);
        await Assert.That(topRow != topCol).IsTrue();
        var offsets = new Vector3d[controls.Length];
        for (var i = 0; i < rows; i++)
            for (var j = 0; j < cols; j++)
                if (topRow ? i == rows - 1 && j > 0 && j < cols - 1 : j == cols - 1 && i > 0 && i < rows - 1)
                    offsets[i * cols + j] = new(0, .5, 0);
        var field = new SplineOffsetField(basis.DegreeU, basis.DegreeV, Unit(basis.KnotsU, rows), Unit(basis.KnotsV, cols), offsets);
        await Assert.That(field.IsOnNet(basis)).IsTrue();
        var output = BrepOperations.ApplyFaceOffsetField(input, wall, field);
        var result = BrepConverter.ToKernel(output);
        var displaced = result.GetFaceControlSurface(wall);
        var peak = await CheckSamples(basis, displaced, field);
        await Assert.That(peak).IsGreaterThan(.2);
        await Assert.That(peak).IsEqualTo(.375).Within(1e-12);
        var back = Enumerable.Range(0, input.Faces.Length).Single(i => i != wall.Index && i != top.Index && i != bottom.Index);
        await SameFace(input, output, bottom.Index);
        await SameBackWall(input, output, back);
        await Assert.That(output.Faces[top.Index].Plane).IsEqualTo(input.Faces[top.Index].Plane);
        var cap = input.Faces[top.Index].Loops.Single();
        await Assert.That(output.Faces[top.Index].Loops.Single()).IsEqualTo(cap);
        var originalTrims = input.Loops[cap].Trims;
        var changedTrims = output.Loops[cap].Trims;
        await Assert.That(changedTrims.Select(trim => trim.Edge).SequenceEqual(originalTrims.Select(trim => trim.Edge))).IsTrue();

        var rail = source.GetFaceEdgeIds(wall).Single(id =>
            source.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == top));
        var follower = source.GetRadialEdgeUses(rail).ToArray().Single(use => use.Face == top);
        await Assert.That(JsonSerializer.Serialize(changedTrims[follower.TrimIndex].ParameterCurve))
            .IsNotEqualTo(JsonSerializer.Serialize(originalTrims[follower.TrimIndex].ParameterCurve));
        // field.rs selects the whole top row, including the two corners.
        // Their incident uprights are rebuilt even though both ends stay put.
        var uprights = source.GetFaceEdgeIds(wall)
            .Where(id => source.GetRadialEdgeUses(id).ToArray().Any(use => use.Face.Index == back))
            .ToArray();
        await Assert.That(uprights.Length).IsEqualTo(2);
        await Assert.That(uprights.Distinct().Count()).IsEqualTo(2);
        foreach (var upright in uprights)
            await SameUpright(input, output, source, result, upright);
        for (var i = 0; i < input.Edges.Length; i++)
            if (i != rail.Index && !uprights.Contains(new BrepEdgeId(i)))
                await Assert.That(JsonSerializer.Serialize(output.Edges[i])).IsEqualTo(JsonSerializer.Serialize(input.Edges[i]));
        await CheckCrest(source, rail, 1.5);
        await CheckCrest(result, rail, 1.875);
        // X'(t)=3+6t(1−t). The old arched section integrates to 4.2.
        // The new top Y is 1.25 times the old and the lower rim stays fixed.
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(8.4).Within(1e-6);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(9.45).Within(1e-6);
        await CheckSolid(source, result);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
    }

    private static (BrepRecord Record, BrepFaceId Wall, BrepFaceId Top, BrepFaceId Bottom) WavyWall()
    {
        // Same capped fixture as RefitWallFollowerParityTests. The exact plane
        // form of each affine support retains its original loop parameterization.
        var arch = new BSplineCurve(3, [default, new(1, 2, 0), new(3, 2, 0), new(4, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
        var body = BrepPrimitives.CreateExtrusion([arch, new LineSegment3d(new(4, 0, 0), default)], new(0, 0, 1), 2);
        var input = BrepConverter.ToRecordWithRadialUses(body);
        var faces = input.Faces.ToBuilder();
        var wall = Enumerable.Range(0, faces.Count).Single(i => body.Faces[i].NurbsForm is { DegreeU: 1, DegreeV: 3 });
        for (var i = 0; i < faces.Count; i++)
        {
            if (i == wall)
                continue;
            var face = body.Faces[i];
            var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0) ??
                throw new InvalidOperationException("Expected a planar follower.");
            var box = face.Surface.ActiveSurfaceBounds;
            var source = faces[i];
            faces[i] = FaceRecord.FromPlane(SurfaceConverter.WritePlane(plane),
                new(box.Min.X, box.Min.Y, box.Max.X, box.Max.Y), source.Loops, source.FirstSideIsReversed, source.MassAttribute)
                with { Tolerance = source.Tolerance };
        }
        return (input with { Faces = faces.ToImmutable() }, new(wall), Cap(2), Cap(0));

        BrepFaceId Cap(double z) => new(Enumerable.Range(0, body.Faces.Length)
            .Single(i => body.Faces[i].NurbsForm.ControlPoints.ToArray().All(point => Math.Abs(point.Z - z) < 1e-9)));
    }

    private static double[] Unit(ReadOnlySpan<double> knots, int count)
    {
        var degree = knots.Length - count - 1;
        var first = knots[degree];
        var width = knots[count] - first;
        return knots.ToArray().Select(k => (k - first) / width).ToArray();
    }

    // face_point_at: both supports are evaluated on their own native knot boxes.
    private static Point3d Station(BSplineSurface surface, double s, double t)
    {
        var (a, b) = surface.DomainU;
        var (c, d) = surface.DomainV;
        return surface.Evaluate(a + (b - a) * s, c + (d - c) * t);
    }

    private static async Task<double> CheckSamples(BSplineSurface original, BSplineSurface installed, SplineOffsetField field)
    {
        var peak = 0d;
        foreach (var s in Samples)
            foreach (var t in Samples)
            {
                var p = Station(original, s, t);
                var q = Station(installed, s, t);
                var expected = FieldAt(field, s, t);
                var gap = q.OffsetFrom(p);
                await Near(gap.X, expected.X);
                await Near(gap.Y, expected.Y);
                await Near(gap.Z, expected.Z);
                peak = Math.Max(peak, Math.Abs(gap.Y));
            }
        return peak;
    }

    // Independent tensor sum over the saved vectors. Start from the active
    // degree-zero interval and elevate the basis by the Cox–de Boor recurrence.
    private static Vector3d FieldAt(SplineOffsetField field, double s, double t)
    {
        var u = Basis(field.KnotsU, field.DegreeU, s);
        var v = Basis(field.KnotsV, field.DegreeV, t);
        var vectors = field.Vectors;
        var sum = default(Vector3d);
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
                sum = sum.Add(vectors[i * v.Length + j].Scale(u[i] * v[j]));
        return sum;
    }

    private static double[] Basis(ReadOnlySpan<double> knots, int degree, double t)
    {
        var count = knots.Length - degree - 1;
        var row = new double[knots.Length - 1];
        var span = degree;
        while (span + 1 < count && knots[span + 1] <= t)
            span++;
        row[span] = 1;
        for (var p = 1; p <= degree; p++)
            for (var i = span - p; i <= span; i++)
            {
                var left = knots[i + p] - knots[i];
                var right = knots[i + p + 1] - knots[i + 1];
                row[i] = (left == 0 ? 0 : (t - knots[i]) * row[i] / left) +
                         (right == 0 ? 0 : (knots[i + p + 1] - t) * row[i + 1] / right);
            }
        return row[..count];
    }

    // face_cvs.rs:2240–2270. Reprojecting the straight top edge can
    // replace a segment by a degree-one spline in another clock. Compare
    // the support and the ordered edge IDs with every authored UV control.
    private static async Task SameBackWall(BrepRecord before, BrepRecord after, int face)
    {
        await Assert.That(after.Faces[face].Plane).IsEqualTo(before.Faces[face].Plane);
        var original = before.Loops[before.Faces[face].Loops.Single()].Trims;
        var rebuilt = after.Loops[after.Faces[face].Loops.Single()].Trims;
        await Assert.That(rebuilt.Length).IsEqualTo(original.Length);
        for (var i = 0; i < original.Length; i++)
        {
            await Assert.That(rebuilt[i].Edge).IsEqualTo(original[i].Edge);
            var expected = Controls(original[i].ParameterCurve);
            var actual = Controls(rebuilt[i].ParameterCurve);
            await Assert.That(actual.SequenceEqual(expected)).IsTrue();
        }

        static IEnumerable<Coordinate3> Controls(CurveRecord trim) => trim switch
        {
            SegmentRecord line => [line.Start, line.End],
            SplineCurveRecord spline when spline.Weights.IsDefaultOrEmpty => spline.Controls,
            SplineCurve2dRecord uv => uv.Controls.Select(p => new Coordinate3(p.X, p.Y, 0)),
            _ => throw new InvalidOperationException("Expected a polynomial UV trim on the back wall."),
        };
    }

    // surface_cvs.rs::splice_judged copies the side's curve and clock.
    // An affine two-pole spline and a segment trace the same directed path
    // once each is mapped over its own full interval.
    private static async Task SameUpright(BrepRecord before, BrepRecord after, Brep source, Brep result, BrepEdgeId id)
    {
        var original = before.Edges[id.Index];
        var rebuilt = after.Edges[id.Index];
        await Assert.That(rebuilt.StartVertex).IsEqualTo(original.StartVertex);
        await Assert.That(rebuilt.EndVertex).IsEqualTo(original.EndVertex);
        var start = original.StartVertex ?? throw new InvalidOperationException("Missing upright start.");
        var end = original.EndVertex ?? throw new InvalidOperationException("Missing upright end.");
        var a = before.Vertices[start].Point;
        var b = before.Vertices[end].Point;
        await Assert.That(after.Vertices[start].Point).IsEqualTo(a);
        await Assert.That(after.Vertices[end].Point).IsEqualTo(b);
        await Assert.That(a.X).IsEqualTo(b.X);
        await Assert.That(a.X == 0 || a.X == 4).IsTrue();
        await Assert.That(a.Y).IsEqualTo(0d);
        await Assert.That(b.Y).IsEqualTo(0d);
        await Assert.That(Math.Min(a.Z, b.Z)).IsEqualTo(0d);
        await Assert.That(Math.Max(a.Z, b.Z)).IsEqualTo(2d);
        await Assert.That(Controls(original).SequenceEqual([a, b])).IsTrue();
        await Assert.That(Controls(rebuilt).SequenceEqual([a, b])).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(id).SequenceEqual(source.GetRadialEdgeUses(id))).IsTrue();

        static Coordinate3[] Controls(EdgeRecord edge) => edge.Curve switch
        {
            SegmentRecord line when edge.Start == 0 && edge.End == 1 => [line.Start, line.End],
            SplineCurveRecord spline when spline.Degree == 1 && spline.Weights.IsDefaultOrEmpty && edge.Start < edge.End &&
                spline.Knots.SequenceEqual([edge.Start, edge.Start, edge.End, edge.End]) => [.. spline.Controls],
            _ => throw new InvalidOperationException("Expected one full polynomial segment on the upright."),
        };
    }

    private static async Task SameFace(BrepRecord before, BrepRecord after, int face)
    {
        await Assert.That(JsonSerializer.Serialize(after.Faces[face])).IsEqualTo(JsonSerializer.Serialize(before.Faces[face]));
        foreach (var loop in before.Faces[face].Loops)
            await Assert.That(JsonSerializer.Serialize(after.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(before.Loops[loop]));
    }

    private static async Task CheckCrest(Brep body, BrepEdgeId id, double expected)
    {
        var edge = body.GetEdge(id);
        var station = edge.Curve.Evaluate((edge.Interval.Min + edge.Interval.Max) / 2);
        await Near(station.X, 2);
        await Near(station.Y, expected);
        await Near(station.Z, 2);
    }

    private static async Task CheckSolid(Brep source, Brep result)
    {
        await Assert.That(result.Faces.Length).IsEqualTo(source.Faces.Length);
        await Assert.That(result.Edges.Length).IsEqualTo(source.Edges.Length);
        await Assert.That(result.Vertices.Length).IsEqualTo(source.Vertices.Length);
        await Assert.That(result.Loops.Length).IsEqualTo(source.Loops.Length);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
        for (var i = 0; i < result.Edges.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            await Assert.That(result.GetRadialEdgeUses(edge).SequenceEqual(source.GetRadialEdgeUses(edge))).IsTrue();
            await Assert.That(result.CheckEdgeGeometry(edge, checkFaceGaps: true).Issues).IsEqualTo(BrepEdgeGeometryIssues.None);
            await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out var gap) && gap <= 1e-8).IsTrue();
        }
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static async Task Near(double actual, double expected) =>
        await Assert.That(actual).IsEqualTo(expected).Within(1e-12);
}
