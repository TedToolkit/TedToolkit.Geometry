// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the trim extension cases in topology/brep/trim_extend.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarTrimExtensionTests
{
    [Test]
    [Arguments("bottom", 0)]
    [Arguments("right", 1)]
    [Arguments("top", 2)]
    [Arguments("left", 3)]
    [Arguments("through", 2)]
    [Arguments("through-miss", 2)]
    [Arguments("through-inside", 2)]
    [Arguments("trapezoid", 2)]
    [Arguments("crossed", 2)]
    [Arguments("arc", 2)]
    [Arguments("parallel", 3)]
    [Arguments("curved-through", 2)]
    [Arguments("tangent-link", 0)]
    [Arguments("hole", 2)]
    [Arguments("closed-circle", 0)]
    [Arguments("spline-fit", 2)]
    [Arguments("invalid-distance", 2)]
    public async Task Should_match_pinned_trim_growth_and_refusals(string key, int picked)
    {
        var native = (await SolidCoreReference.ReadObservations("planar_trim_extension", "TEDTOOLKIT_PLANAR_TRIM_EXTENSION_REFERENCE"))[key];
        var record = ReadSheet(key);
        var id = new BrepEdgeId(picked);
        var extension = () => key switch
        {
            "through" => BrepOperations.ExtendPlanarTrimThrough(record, new(0), id, new(0, 13, 0)),
            "through-miss" => BrepOperations.ExtendPlanarTrimThrough(record, new(0), id, new(3, 13, 0)),
            "through-inside" => BrepOperations.ExtendPlanarTrimThrough(record, new(0), id, new(3, 4, 0)),
            "curved-through" => BrepOperations.ExtendPlanarTrimThrough(record, new(0), id, new(5, 15, 0)),
            _ => BrepOperations.ExtendPlanarTrim(record, new(0), id, key == "crossed" ? 7 : key == "invalid-distance" ? 0 : 5),
        };
        if (native[0] == 0)
        {
            if (key == "invalid-distance")
                await Assert.That(() => extension()).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(() => extension()).Throws<NotSupportedException>();
            return;
        }

        var actual = extension();
        actual.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var kernel = BrepConverter.ToKernel(actual.Body, validateTopology: true);
        await Assert.That(kernel.IsOrientedSheet).IsTrue();
        await Assert.That(actual.Body.Faces.Length).IsEqualTo(1);
        await Assert.That(actual.Body.Faces[0].Plane).IsEqualTo(record.Faces[0].Plane);
        await Assert.That(actual.Body.Faces[0].MassAttribute).IsEqualTo(record.Faces[0].MassAttribute);
        await Assert.That(actual.Body.Loops.Length).IsEqualTo(record.Loops.Length);
        await Assert.That(actual.Edges.Select(x => x.Source.Index).Order().SequenceEqual(Enumerable.Range(0, record.Edges.Length))).IsTrue();

        var movedEdge = actual.Body.Edges[actual.Edges.Single(edge => edge.Source == id).Result.Index];
        var points = actual.Body.Vertices.Select(v => v.Point).ToArray();
        var ends = new[] { points[movedEdge.StartVertex!.Value], points[movedEdge.EndVertex!.Value] }.OrderBy(p => p.X).ThenBy(p => p.Y).ToArray();
        double[] result = [1, points.Length, actual.Body.Edges.Length, actual.Edges.Length, actual.AddedEdges.Length,
            ends[0].X, ends[0].Y, ends[1].X, ends[1].Y, points.Min(p => p.X), points.Min(p => p.Y), points.Max(p => p.X), points.Max(p => p.Y)];
        var tolerance = key == "spline-fit" ? 3e-5 : 1e-7;
        for (var i = 0; i < result.Length; i++)
            await Assert.That(result[i]).IsEqualTo(native[i]).Within(tolerance);

        if (key is "arc" or "closed-circle")
        {
            var radius = key == "arc" ? 10d : 9d;
            await Assert.That(((CircleRecord)movedEdge.CurveLabel!).Radius).IsEqualTo(radius).Within(1e-12);
            if (key == "closed-circle")
                await Assert.That(BrepOperations.Measure(actual.Body).SurfaceArea).IsEqualTo(Math.PI * radius * radius).Within(1e-5);
        }
        if (key == "tangent-link")
        {
            var link = (SegmentRecord)actual.Body.Edges[actual.AddedEdges[0].Index].Curve;
            await Assert.That(link.Start).IsEqualTo(new Coordinate3(10, -5, 0));
            await Assert.That(link.End).IsEqualTo(new Coordinate3(10, 0, 0));
        }
        if (key == "hole")
        {
            foreach (var oldEdge in actual.Edges.Where(e => e.Source.Index >= 4))
                await Assert.That(actual.Body.Edges[oldEdge.Result.Index].Curve).IsEqualTo(record.Edges[oldEdge.Source.Index].Curve);
            await Assert.That(BrepOperations.Measure(actual.Body).SurfaceArea).IsEqualTo(113d).Within(1e-7);
        }
    }

    [Test]
    public async Task Should_preserve_the_original_skew_chart_and_extend_in_model_units()
    {
        var plane = new PlanarSurface3d(new(4, 3, 2), new(2, 0, 0), new(1, 2, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 4, 3));
        var extension = sheet.ExtendPlanarTrim(new(0), new(0), 3);
        var edge = extension.Body.GetEdge(extension.Edges.Single(item => item.Source.Index == 0).Result);
        await Assert.That(extension.Body.GetFace(extension.Face).Plane).IsEqualTo(plane);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Min).Y).IsEqualTo(0d).Within(1e-12);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Max).Y).IsEqualTo(0d).Within(1e-12);
        await Assert.That(sheet.GetEdge(new(0)).Curve.Evaluate(0).Y).IsEqualTo(3d).Within(1e-12);
    }

    internal static BrepRecord ReadSheet(string key)
    {
        Coordinate3[] points = key switch
        {
            "trapezoid" or "crossed" => [new(0, 0, 0), new(10, 0, 0), new(7, 6, 0), new(2, 6, 0)],
            "arc" or "parallel" or "curved-through" or "spline-fit" => [new(0, 0, 0), new(10, 0, 0), new(10, 5, 0), new(0, 5, 0)],
            "tangent-link" => [new(0, 0, 0), new(10, 0, 0), new(0, 10, 0)],
            "closed-circle" => [new(4, 0, 0)],
            "hole" => [new(0, 0, 0), new(9, 0, 0), new(9, 8, 0), new(0, 8, 0), new(2, 2, 0), new(2, 4, 0), new(4, 4, 0), new(4, 2, 0)],
            _ => [new(0, 0, 0), new(9, 0, 0), new(9, 8, 0), new(0, 8, 0)],
        };
        var xAxis = new Coordinate3(1, 0, 0);
        var yAxis = new Coordinate3(0, 1, 0);
        var plane = new PlaneSurfaceRecord(default, xAxis, yAxis);
        var domain = new FaceDomainRecord(-10, -10, 20, 20);
        var edges = new EdgeRecord[points.Length];
        var outerCount = Math.Min(points.Length, 4);
        for (var i = 0; i < edges.Length; i++)
        {
            var next = i == outerCount - 1 ? 0 : i == 7 ? 4 : i + 1;
            edges[i] = new(new SegmentRecord(points[i], points[next]), 0, 1, i, next, false, null);
        }
        if (key is "arc" or "parallel" or "curved-through")
            edges[2] = Arc(new(5, 5, 0), 5, Math.PI, 2, 3);
        if (key == "tangent-link")
            edges[1] = Arc(default, 10, Math.PI / 2, 1, 2);
        if (key == "closed-circle")
            edges[0] = Arc(default, 4, Math.Tau, 0, 0);
        if (key == "spline-fit")
            edges[2] = new(new SplineCurveRecord(2, [points[2], new(5, 7, 0), points[3]], [0, 0, 0, 1, 1, 1], []), 0, 1, 2, 3, false, null);

        ImmutableArray<LoopRecord> loops = key == "hole" ? [Loop(0, outerCount), Loop(outerCount, 4)] : [Loop(0, outerCount)];
        var face = FaceRecord.FromPlane(plane, domain, loops.Length == 1 ? [0] : [0, 1], massAttribute: new(2, 1));
        return new(BrepRecord.CurrentVersion, [.. points.Select(p => new VertexRecord(p, null))], [.. edges], loops, [face],
            [new([new(0, false), new(0, true)], [])], [new(true, false, [new(0, false)])]);

        EdgeRecord Arc(Coordinate3 center, double radius, double angle, int start, int end) =>
            BrepConverter.WithAnalyticEdgeForm(new(new CircleRecord(center, xAxis, yAxis, radius), 0, angle, start, end, false, null));

        LoopRecord Loop(int start, int count) =>
            BrepConverter.TryRecoverExactParameterLoop(SurfaceConverter.ToKernel(plane), edges,
                Enumerable.Range(start, count).Select(i => new ParameterLoopUse(i)).ToArray(), out var loop)
                ? loop : throw new InvalidOperationException("The fixture has exact planar trims.");
    }
}
