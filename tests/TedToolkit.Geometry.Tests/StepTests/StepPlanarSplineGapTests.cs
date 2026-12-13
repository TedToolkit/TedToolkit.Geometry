// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly_tests.rs::a_spline_edge_off_its_plane_between_the_even_samples_keeps_its_face.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPlanarSplineGapTests
{
    private const double StatedTolerance = 1e-6;

    /// <summary>Keeps the planar solid when the narrow spline excursion fits the local edge allowance.</summary>
    [Test]
    [Arguments(0d, true)]
    [Arguments(.001, true)]
    [Arguments(.75, false)]
    public async Task Should_cover_a_planar_edge_gap_between_even_samples(double lift, bool accepted)
    {
        var exchange = WriteBoxWithSpline(lift, out var sourceEdge);
        var result = StepGeometryReader.ReadSolids(exchange);
        if (!accepted)
        {
            await Assert.That(result.Bodies.IsEmpty).IsTrue();
            await Assert.That(result.Failures.Single().Message)
                .Contains($"STEP instance #{sourceEdge}. The spline lies off its plane beyond the allowed edge tolerance.");
            return;
        }

        await Assert.That(result.Failures.IsEmpty).IsTrue()
            .Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var body = result.Bodies.Single();
        var context = StepRepresentationContext.Read(exchange, body.RepresentationContextId!.Value);
        await Assert.That(context.DistanceUncertaintyMillimeters!.Value).IsEqualTo(StatedTolerance).Within(1e-14);
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(StatedTolerance).Within(1e-14);

        var record = body.Record;
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 12, 8));
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        var spline = record.Edges.Single(edge => edge.Curve is SplineCurveRecord { Degree: 3 });
        var edgeId = new BrepEdgeId(record.Edges.IndexOf(spline));
        var edge = solid.GetEdge(edgeId);
        var uses = solid.GetRadialEdgeUses(edgeId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);

        // The normal excursion has a maximum of two thirds of the lifted cubic control's displacement.
        var point = edge.Curve.Evaluate(.98);
        await Assert.That(point.Z).IsEqualTo(30 + 2d * lift / 3).Within(1e-12);
        await Assert.That(spline.Tolerance).IsEqualTo(Math.Max(StatedTolerance, 2 * lift)).Within(1e-12);
        var start = solid.GetVertex(edge.StartVertex!.Value).Point;
        var end = solid.GetVertex(edge.EndVertex!.Value).Point;
        var largestGap = 0d;
        foreach (var use in uses)
        {
            var face = solid.GetFace(use.Face);
            var trim = solid.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var first = trim.ParameterCurve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var last = trim.ParameterCurve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var atPeak = trim.ParameterCurve.Evaluate(.98);
            var plane = face.Plane!;
            await Assert.That(plane.Evaluate(first.X, first.Y).OffsetFrom(start).Length).IsLessThanOrEqualTo(1e-12);
            await Assert.That(plane.Evaluate(last.X, last.Y).OffsetFrom(end).Length).IsLessThanOrEqualTo(1e-12);
            var gap = plane.Evaluate(atPeak.X, atPeak.Y).OffsetFrom(point).Length;
            await Assert.That(gap).IsLessThanOrEqualTo(Math.Max(spline.Tolerance, 1e-12));
            largestGap = Math.Max(largestGap, gap);
        }
        await Assert.That(largestGap).IsEqualTo(2d * lift / 3).Within(1e-12);

        for (var i = 0; i < record.Vertices.Length; i++)
        {
            var expected = i == spline.StartVertex || i == spline.EndVertex ? spline.Tolerance : StatedTolerance;
            await Assert.That(record.Vertices[i].Tolerance).IsEqualTo(expected);
        }
        await Assert.That(record.Edges.Where(edge => edge != spline).All(edge => edge.Tolerance == StatedTolerance)).IsTrue();
    }

    /// <summary>Preserves the working-tolerance refusal when an owning plane has an authored pcurve.</summary>
    [Test]
    public async Task Should_keep_the_existing_limit_for_a_matching_authored_pcurve()
    {
        var exchange = WriteBoxWithSpline(.001, out _, preservePcurves: true);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains("A boundary cannot be lifted from the planar chart within tolerance.");
    }

    private static StepExchange WriteBoxWithSpline(double lift, out ulong sourceEdge, bool preservePcurves = false)
    {
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30));
        var source = StepPartWriter.Write([new(box, "planar spline-edge gap", StatedTolerance)]).Text;
        var exchange = StepPart21.Parse(source);
        var topology = new StepGeometryRecordReader(exchange);
        var geometry = new StepGeometryReader(exchange);
        var edge = exchange.Entities.Values.Where(entity => entity.Name == "EDGE_CURVE")
            .Select(entity => topology.ReadTopologyEdge(entity.Id))
            .Single(candidate =>
            {
                var first = ReadVertex(candidate.StartVertexId);
                var last = ReadVertex(candidate.EndVertexId);
                return first.Y == 0 && last.Y == 0 && first.Z == 30 && last.Z == 30 &&
                    ((first.X == 0 && last.X == 10) || (first.X == 10 && last.X == 0));
            });
        sourceEdge = edge.Id;
        var firstId = exchange.Entities.Keys.Max() + 1;
        var sense = ReadVertex(edge.StartVertexId).X == 0 ? ".T." : ".F.";

        // Greville stations make X(t) = 10t. The only off-plane control has Z = 30 + lift.
        double[] knots = [0, 0, 0, 0, .95, .96, .97, .98, .99, 1, 1, 1, 1];
        var added = new StringBuilder();
        for (var i = 0; i < 9; i++)
        {
            var x = 10 * (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3;
            var z = i == 5 ? 30 + lift : 30;
            added.AppendLine($"#{firstId + (ulong)i}=CARTESIAN_POINT('',({Real(x)},0.,{Real(z)}));");
        }

        var points = string.Join(",", Enumerable.Range(0, 9).Select(i => $"#{firstId + (ulong)i}"));
        var spline = firstId + 9;
        added.AppendLine($"#{spline}=B_SPLINE_CURVE_WITH_KNOTS('',3,({points}),.UNSPECIFIED.,.F.,.F.,(4,1,1,1,1,1,4),(0.,0.95,0.96,0.97,0.98,0.99,1.),.UNSPECIFIED.);");

        var carrier = spline;
        if (preservePcurves)
        {
            var original = exchange.Entities[edge.CurveId];
            if (original.Name != "SURFACE_CURVE" || original.Parameters[2] is not StepParameter.List
                { Items: [StepParameter.Reference first, StepParameter.Reference second] })
                throw new InvalidOperationException("The written box edge must have pcurves on its two owning planes.");
            carrier++;
            added.AppendLine($"#{carrier}=SURFACE_CURVE('',#{spline},(#{first.Id},#{second.Id}),.CURVE_3D.);");
        }

        var startOfEdge = source.IndexOf($"#{edge.Id}=", StringComparison.Ordinal);
        var endOfEdge = source.IndexOf(';', startOfEdge);
        var replacement = $"#{edge.Id}=EDGE_CURVE('',#{edge.StartVertexId},#{edge.EndVertexId},#{carrier},{sense});";
        var text = string.Concat(source[..startOfEdge], replacement, source[(endOfEdge + 1)..]);
        return StepPart21.Parse(text.Insert(text.LastIndexOf("ENDSEC;", StringComparison.Ordinal), added.ToString()));

        Point3d ReadVertex(ulong id) => geometry.ReadPoint(topology.ReadTopologyVertex(id).PointId);
        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
