// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two-bound coil wire cases in the pinned kernel's step_in/tests.rs (#20575).

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepCoilWireNoSeamTests
{
    [Test]
    [Arguments(1e-5, false)]
    [Arguments(.007, false)]
    [Arguments(.008, false)]
    [Arguments(.008, true)]
    public async Task Should_keep_the_original_two_rim_vertices_when_a_crossing_is_within_tolerance(
        double tolerance, bool sameDirection)
    {
        // The pinned STEP importer keeps both original rim clocks at these uncertainties.
        // Changing the upper wall use to the lower use's winding is refused.
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_coil_wire_two_bounds_scale1_002.stp");
        var source = (await File.ReadAllTextAsync(path)).Replace("LENGTH_MEASURE(1.E-5)",
            FormattableString.Invariant($"LENGTH_MEASURE({tolerance:E17})"), StringComparison.Ordinal);
        if (sameDirection)
            source = source.Replace("#341=ORIENTED_EDGE('',*,*,#337,.F.);", "#341=ORIENTED_EDGE('',*,*,#337,.T.);",
                StringComparison.Ordinal);

        var imported = StepGeometryReader.ReadSolids(StepPart21.Parse(source));
        if (sameDirection)
        {
            await Assert.That(imported.Bodies.IsEmpty).IsTrue();
            await Assert.That(imported.Failures.Single().Message).Contains("STEP instance #344");
            return;
        }

        await Assert.That(imported.Failures.IsEmpty).IsTrue()
            .Because(string.Join(" | ", imported.Failures.Select(issue => issue.Message)));
        var body = imported.Bodies.Single();
        var record = body.Record;
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(tolerance);
        await Assert.That((record.Vertices.Length, record.Edges.Length, record.Faces.Length)).IsEqualTo((2, 3, 3));
        if (tolerance > 1e-5)
        {
            await Assert.That(record.Edges.All(edge => edge.Tolerance == tolerance)).IsTrue();
            await Assert.That(record.Vertices.All(vertex => vertex.Tolerance == tolerance)).IsTrue();
        }
        var rims = record.Edges.Where(edge => edge.StartVertex == edge.EndVertex).OrderBy(edge => edge.End).ToArray();
        await Assert.That(rims.Select(edge => new ParameterInterval(edge.Start, edge.End))
            .SequenceEqual([new(0, 4), new(0, 96)])).IsTrue();
        var wall = record.Faces[body.FaceOrigins.IndexOf(344UL)];
        var loop = record.Loops[wall.Loops.Single()];
        var seam = loop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
        await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();
    }

    /// <summary>Closes the wall between two authored orbits with one shared seam in their original chart.</summary>
    [Test]
    // Sampled source-wall residuals plus the pinned .001 mm fit allowance, rounded up.
    [Arguments("scale1_002", 22, 1.125, .003, .005, 64.74620508932536)]
    [Arguments("pitch3_spans16_scale1", 16, 3d, .004, .012, 74.34032775010533)]
    [Arguments("pitch3_spans16_scale0_998", 16, 3d, .005, .013, 74.0432638004159)]
    [Arguments("pitch3_spans22_scale0_998", 22, 3d, .005, .007, 74.0432638004159)]
    [Arguments("pitch1_125_spans22_scale0_996", 22, 1.125, .006, .008, 63.973123003386625)]
    public async Task Should_sew_two_closed_coil_rims_along_their_common_seam(string fixture, int spans, double pitch,
        double startWallLimit, double cutWallLimit, double nativeVolume)
    {
        // These source-derived files retain the authored entity order. The 16-span layout has 54 fewer wall controls.
        var (ringSource, cutSource, wallOrigin, startOrigin, endOrigin, solidSource, contextSource) = spans == 16
            ? (180UL, 283UL, 290UL, 299UL, 308UL, 310UL, 311UL)
            : (234UL, 337UL, 344UL, 353UL, 362UL, 364UL, 365UL);
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", $"step_coil_wire_two_bounds_{fixture}.stp");
        var exchange = StepPart21.Parse(File.ReadAllText(path));
        await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "EDGE_CURVE")).IsEqualTo(2);
        await Assert.That(exchange.Entities.Values.Any(entity => entity.Name == "PCURVE")).IsFalse();
        var imported = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(issue => issue.Message)));
        await Assert.That(imported.Bodies.Length).IsEqualTo(1);

        var body = imported.Bodies[0];
        var record = body.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var kernel = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.EntityId).IsEqualTo(solidSource);
        await Assert.That(body.RepresentationContextId).IsEqualTo((ulong?)contextSource);
        await Assert.That(body.ToleranceMillimeters).IsEqualTo(1e-5);
        await Assert.That(kernel.IsManifoldSolid).IsTrue();
        await Assert.That(body.FaceOrigins.Order().SequenceEqual(new[] { wallOrigin, startOrigin, endOrigin })).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo(3);
        await Assert.That(record.Vertices.Length).IsEqualTo(2);
        await Assert.That(record.Edges.Length).IsEqualTo(3);

        var wallIndex = body.FaceOrigins.IndexOf(wallOrigin);
        var wallFace = kernel.GetFace(new(wallIndex));
        var wallSurface = new BrepFaceSurface3d(wallFace);
        var wallLoop = record.Loops[record.Faces[wallIndex].Loops.Single()];
        await Assert.That(wallLoop.Trims.Length).IsEqualTo(4);
        var seam = wallLoop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
        var seamId = new BrepEdgeId(seam[0].Edge!.Value);
        var seamEdge = kernel.GetEdge(seamId);
        await Assert.That(seamEdge.StartVertex).IsNotEqualTo(seamEdge.EndVertex);
        await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        await Assert.That(record.Edges[seamId.Index].Tolerance).IsEqualTo(1e-5);
        var seamUses = kernel.GetRadialEdgeUses(seamId).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        await Assert.That(seamUses.All(use => use.Face.Index == wallIndex)).IsTrue();
        await Assert.That(seamUses.Count(use => use.IsUpper)).IsEqualTo(1);

        var lowerSide = ReadTrim(seam.Single(trim => ReadTrim(trim).Evaluate(seamEdge.Interval.Midpoint).X == wallSurface.Domain.U.Min));
        var upperSide = ReadTrim(seam.Single(trim => ReadTrim(trim).Evaluate(seamEdge.Interval.Midpoint).X == wallSurface.Domain.U.Max));
        for (var i = 0; i <= 32; i++)
        {
            var t = seamEdge.Interval.Evaluate(i / 32d);
            var edgePoint = seamEdge.Curve.Evaluate(t);
            var a = lowerSide.Evaluate(t);
            var b = upperSide.Evaluate(t);
            await Assert.That(a.X).IsEqualTo(wallSurface.Domain.U.Min);
            await Assert.That(b.X).IsEqualTo(wallSurface.Domain.U.Max);
            await Assert.That(a.Y).IsEqualTo(b.Y);
            await Assert.That(wallSurface.Evaluate(a).OffsetFrom(edgePoint).Length).IsLessThanOrEqualTo(1e-7);
            await Assert.That(wallSurface.Evaluate(b).OffsetFrom(edgePoint).Length).IsLessThanOrEqualTo(1e-7);
        }

        var reader = new StepGeometryReader(exchange, body.RepresentationContextId);
        await Assert.That(reader.Context.DistanceUncertaintyMillimeters).IsEqualTo((double?)1e-5);
        // STEP allowances sampled in the two original edge charts on the archived provider.
        var (nativeStartTolerance, nativeCutTolerance) = fixture switch
        {
            "scale1_002" => (0.0034302299116658356, 0.0056613083916430915),
            "pitch3_spans16_scale1" => (0.006716796319027635, 0.022296035998093343),
            "pitch3_spans16_scale0_998" => (0.010003362726389759, 0.025582188068052993),
            "pitch3_spans22_scale0_998" => (0.010003362726389759, 0.01582819483419553),
            "pitch1_125_spans22_scale0_996" => (0.013289929133751748, 0.015524620773480264),
            _ => throw new InvalidOperationException($"No pinned rim allowances for {fixture}.")
        };
        foreach (var (sourceId, faceOrigin, maximumWallGap) in new (ulong Edge, ulong Cap, double Gap)[]
                 {
                     (ringSource, startOrigin, startWallLimit), (cutSource, endOrigin, cutWallLimit),
                 })
        {
            var authored = reader.ReadEdge(sourceId);
            var capIndex = body.FaceOrigins.IndexOf(faceOrigin);
            var capFace = kernel.GetFace(new(capIndex));
            var capSurface = new BrepFaceSurface3d(capFace);
            var capTrim = record.Loops[record.Faces[capIndex].Loops.Single()].Trims.Single();
            var rimId = new BrepEdgeId(capTrim.Edge!.Value);
            var rim = kernel.GetEdge(rimId);
            var wallTrim = wallLoop.Trims.Single(trim => trim.Edge == capTrim.Edge);
            var radial = kernel.GetRadialEdgeUses(rimId).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial.Count(use => use.Face.Index == wallIndex)).IsEqualTo(1);
            await Assert.That(radial.Count(use => use.Face.Index == capIndex)).IsEqualTo(1);
            await Assert.That(rim.StartVertex).IsEqualTo(rim.EndVertex);
            await Assert.That(kernel.GetVertex(rim.StartVertex!.Value).Point).IsEqualTo(authored.Start.Point);
            var historical = sourceId == ringSource ? nativeStartTolerance : nativeCutTolerance;
            var proof = StepWindingLiftParityTests.SharedRim(rim, wallFace.NurbsForm, wallTrim,
                capFace.NurbsForm, capTrim, body.ToleranceMillimeters);
            await Assert.That(proof.Stations).IsEqualTo(historical).Within(1e-12);
            if (sourceId == ringSource)
            {
                // The archived provider sampled the quarter-arc chart, not angles.
                // These are the managed E93 proof receipts on the unchanged files.
                await Assert.That(rim.Interval).IsEqualTo(new ParameterInterval(0, 4));
                await Assert.That(rim.Curve is HomogeneousBSplineCurve or BSplineCurve { Weights.IsEmpty: false }).IsTrue();
                var certified = fixture switch
                {
                    "pitch3_spans16_scale1" => .004481243408765275,
                    "pitch3_spans16_scale0_998" => .00667379887863441,
                    "pitch3_spans22_scale0_998" => .006673798878634186,
                    "pitch1_125_spans22_scale0_996" => .00886483709803412,
                    "scale1_002" => .0022888125209483815,
                    _ => throw new InvalidOperationException($"Missing lift receipt for {fixture}.")
                };
                await Assert.That(proof.Accepted).IsGreaterThan(0);
                await Assert.That(proof.Target).IsEqualTo(certified).Within(1e-12);
                await Assert.That(proof.Target).IsLessThan(proof.Stations);
            }
            else if (fixture != "scale1_002")
            {
                // A single station exceeds half the file's 1000-fold cap.
                // Pinning the old allowance here exercises the fallback itself.
                await Assert.That(proof.LargestStation).IsGreaterThan(500 * body.ToleranceMillimeters);
                await Assert.That(proof.Target).IsEqualTo(nativeCutTolerance).Within(1e-12);
                await Assert.That(rim.Tolerance).IsEqualTo(nativeCutTolerance).Within(1e-12);
            }
            var expectedTolerance = proof.Target;
            await Assert.That(record.Edges[rimId.Index].Tolerance).IsEqualTo(expectedTolerance).Within(1e-12);
            await Assert.That(record.Vertices[rim.StartVertex!.Value.Index].Tolerance).IsEqualTo(expectedTolerance).Within(1e-12);
            await Assert.That(rim.Tolerance).IsGreaterThan(1e-5);
            await Assert.That(rim.Tolerance).IsLessThan(Math.Max(.02, 3 * maximumWallGap));

            var isCircle = authored.Curve is Circle3d;
            if (isCircle)
                await Assert.That(record.Edges[rimId.Index].CurveLabel is CircleRecord).IsTrue();
            else
                await Assert.That(rim.Interval).IsEqualTo(authored.Interval);
            var wallCurve = ReadTrim(wallTrim);
            var capCurve = ReadTrim(capTrim);
            var firstUv = wallCurve.Evaluate(rim.Interval.Min);
            var lastUv = wallCurve.Evaluate(rim.Interval.Max, SplineKnotSide.Left);
            await Assert.That(firstUv.X).IsEqualTo(wallSurface.Domain.U.Min);
            await Assert.That(lastUv.X).IsEqualTo(wallSurface.Domain.U.Max);
            await Assert.That(firstUv.Y).IsEqualTo(lastUv.Y);
            var spatialGap = 0d;
            var wallGap = 0d;
            var capGap = 0d;
            for (var i = 0; i <= 512; i++)
            {
                var t = rim.Interval.Evaluate(i / 512d);
                var side = i == 512 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var point = rim.Curve.Evaluate(t, side);
                var authoredParameter = isCircle ? ConicSplineForm.AngleAtParameter(t) : t;
                var uv = wallCurve.Evaluate(t, side);
                if (!wallSurface.Domain.Contains(uv, 1e-8))
                    throw new InvalidOperationException($"Rim #{sourceId} lies outside its wall chart at station {i}.");
                spatialGap = Math.Max(spatialGap, point.OffsetFrom(authored.Curve.Evaluate(authoredParameter, side)).Length);
                wallGap = Math.Max(wallGap, point.OffsetFrom(wallSurface.Evaluate(uv)).Length);
                capGap = Math.Max(capGap, point.OffsetFrom(capSurface.Evaluate(capCurve.Evaluate(t, side))).Length);
            }
            await Assert.That(spatialGap).IsLessThanOrEqualTo(1e-7);
            await Assert.That(wallGap).IsLessThanOrEqualTo(maximumWallGap);
            await Assert.That(capGap).IsLessThanOrEqualTo(1e-7);
            if (!isCircle)
            {
                // At a quarter turn the opposite side is in chart on the next turn for pitch 1.125
                // and the previous turn for pitch 3. Source-net gaps there are about .037–.040 mm and 4.095–4.097 mm, respectively.
                var t = rim.Interval.Evaluate(.25);
                var tracked = wallCurve.Evaluate(t);
                var widePitch = pitch == 3;
                var spare = new Point2d(tracked.X + wallSurface.Domain.U.Length / 2, tracked.Y + (widePitch ? -Math.Tau : Math.Tau));
                await Assert.That(wallSurface.Domain.Contains(spare)).IsTrue();
                var point = rim.Curve.Evaluate(t);
                await Assert.That(point.OffsetFrom(wallSurface.Evaluate(tracked)).Length).IsLessThanOrEqualTo(maximumWallGap);
                await Assert.That(point.OffsetFrom(wallSurface.Evaluate(spare)).Length).IsGreaterThan(widePitch ? 3.5 : .02);
            }
        }

        await Assert.That(Math.Abs(BrepOperations.Measure(record).Volume / nativeVolume - 1)).IsLessThan(.01);

        static ICurve2d ReadTrim(TrimRecord trim) => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
    }
}
