// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class ShellRoundedRibTests
{
    private static Transform3d TiltedPlacement => new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6));

    [Test]
    [Arguments("one-round-meeting", 1d, false, false)]
    [Arguments("one-round-crossing", 2d, false, false)]
    [Arguments("one-round-closed", 1d, false, true)]
    [Arguments("one-round-multi", 1d, false, false)]
    [Arguments("two-round-crossing", 1.6, true, false)]
    [Arguments("two-round-thicker", 2d, true, false)]
    [Arguments("two-round-multi", 1.6, true, false)]
    [Arguments("one-round-tilted", 1d, false, false)]
    [Arguments("one-round-closed-tilted", 1d, false, true)]
    [Arguments("two-round-tilted", 1.6, true, false)]
    [Arguments("one-round-refined", 1d, false, false)]
    [Arguments("one-round-refined-tilted", 1d, false, false)]
    public async Task Should_keep_the_exact_outer_rounds_when_a_rib_cavity_is_consumed(string key, double wall,
        bool doubleRound, bool closed)
    {
        var reference = await SolidCoreReference.ReadObservations("shell_shoulder_cuts", "TEDTOOLKIT_SHELL_SHOULDER_CUTS_REFERENCE");
        var expected = reference[key];
        var source = CreateRib(doubleRound);
        var radius = doubleRound ? .75 : 2;
        var rounds = ReadRounds(source);
        await Assert.That(rounds.Length).IsEqualTo(doubleRound ? 2 : 1);
        await Assert.That(rounds.Length).IsEqualTo((int)expected[7]);
        for (var i = 0; i < rounds.Length; i++)
            source = source.WithFaceMassAttribute(new(rounds[i]), new(2 + i, .5));
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var bottom = Enumerable.Range(0, source.Faces.Length).Single(i => source.GetFace(new(i)).Surface.ControlPoints
            .ToArray().All(point => Math.Abs(point.Z) < 1e-9));
        var twoOpenings = key.EndsWith("-multi", StringComparison.Ordinal);
        var farSide = twoOpenings ? Enumerable.Range(0, source.Faces.Length).Single(i => source.GetFace(new(i)).Surface.ControlPoints
            .ToArray().All(point => Math.Abs((doubleRound ? point.Y : point.X) - 20) < 1e-9)) : -1;
        BrepFaceId[] openings = closed ? [] : twoOpenings ? [new(bottom), new(farSide)] : [new(bottom)];

        var ordinary = BrepOperations.Shell(record, -wall, openings);
        var historical = BrepOperations.ShellWithHistory(record, -wall, openings);
        await Assert.That(JsonSerializer.Serialize(ordinary)).IsEqualTo(JsonSerializer.Serialize(historical.Body));
        ordinary.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(ordinary, validateTopology: true);
        var hasRefinedRound = key.Contains("-refined", StringComparison.Ordinal);
        if (hasRefinedRound)
        {
            var id = new BrepFaceId(ReadRounds(result).Single());
            var face = result.GetFace(id);
            var bounds = face.NurbsForm.ActiveSurfaceBounds;
            var refined = face.NurbsForm
                .InsertKnotU(bounds.U.Evaluate(.37), face.NurbsForm.DegreeU)
                .InsertKnotV(bounds.V.Evaluate(.61));
            var faces = result.Faces.ToArray();
            faces[id.Index] = new BrepFace(refined, face.Loops.ToArray(), face.FirstSideIsReversed,
                face.MassAttribute, face.ModeledDomain, face.SurfaceLabel).WithTolerance(face.Tolerance);
            result = new Brep(result.Vertices.ToArray(), result.Edges.ToArray(), result.Loops.ToArray(), faces,
                result.Shells.ToArray(), result.Regions.ToArray(), result.Tolerance);
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            result = BrepConverter.ToKernel(portable, validateTopology: true);
            var support = result.GetFace(id).NurbsForm;
            await Assert.That(support.KnotsU.Contains(bounds.U.Evaluate(.37))).IsTrue();
            await Assert.That(support.KnotsV.Contains(bounds.V.Evaluate(.61))).IsTrue();
        }
        if (key.EndsWith("-tilted", StringComparison.Ordinal))
        {
            result = result.Transform(TiltedPlacement);
            source = source.Transform(TiltedPlacement);
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            result = BrepConverter.ToKernel(portable, validateTopology: true);
            await Assert.That(result.TryGetVolumeEnclosure(out var placedEnclosure)).IsTrue();
            await Assert.That(placedEnclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
            var remeasured = result.UpdateTolerances();
            await Assert.That(remeasured.Report.MaximumVertexEdgeGap).IsLessThan(1e-10);
            await Assert.That(remeasured.Report.MaximumVertexFaceGap).IsLessThan(1e-10);
            await Assert.That(remeasured.Report.MaximumEdgeFaceGap).IsLessThan(1e-10);
            result = remeasured.Body;
        }
        await Assert.That(expected[0]).IsEqualTo(1);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        var soundness = result.CheckSoundness();
        await Assert.That(soundness.Validation.IsValid).IsTrue();
        await Assert.That(soundness.IsSoundResult(inputWasManifoldSolid: true)).IsEqualTo(expected[0] == 1);
        var enclosure = soundness.VolumeEnclosure!.Value;
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(expected[10]);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(expected[9]);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Regions.Length))
            .IsEqualTo(((int)expected[1], (int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[5]).Within(1e-6);
        var actualVolume = result.GetVolume(1e-8);
        await Assert.That(actualVolume).IsEqualTo(expected[6]).Within(1e-6);

        var length = doubleRound ? 40 : 20;
        var baseHeight = doubleRound ? 10 : 14;
        var sourceVolume = doubleRound ? 9200 - 2 * (1 - Math.PI / 4) * radius * radius * length
            : 5760 + 20 * Math.PI;
        var cavity = (length - 2 * wall) * (20 - (twoOpenings ? 1 : 2) * wall) *
            (baseHeight - (closed ? 2 : 1) * wall);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(sourceVolume).Within(1e-6);
        await Assert.That(actualVolume).IsEqualTo(sourceVolume - cavity).Within(1e-6);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(sourceVolume - cavity);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(sourceVolume - cavity);
        var retained = hasRefinedRound
            ? Enumerable.Range(0, result.Faces.Length).Where(index => result.GetFace(new(index)).MassAttribute.HasValue).ToArray()
            : ReadRounds(result);
        await Assert.That(retained.Length).IsEqualTo(rounds.Length);
        await Assert.That(result.Faces.ToArray().Count(face => face.MassAttribute.HasValue)).IsEqualTo((int)expected[8]);
        foreach (var id in retained)
        {
            var face = result.GetFace(new(id));
            if (!hasRefinedRound)
            {
                var cylinder = (CylinderSurface3d)face.Surface.RecognizeAnalyticSupport(1e-9)!;
                await Assert.That(cylinder.Radius).IsEqualTo(radius).Within(1e-9);
            }
            var sourceId = rounds.Single(idBefore => historical.History.Faces[id].Origins.Contains(BrepHistoryFaceOrigin.Face(0, idBefore)));
            await Assert.That(face.MassAttribute).IsEqualTo(source.GetFace(new(sourceId)).MassAttribute);
            var sourceEdges = source.GetFaceEdgeIds(new(sourceId));
            foreach (var edge in result.GetFaceEdgeIds(new(id)))
                await Assert.That(historical.History.Edges[edge.Index].Origins.OfType<BrepHistoryEdgeOrigin.Edge>()
                    .Any(origin => origin.OperandIndex == 0 && sourceEdges.Contains(new(origin.EdgeIndex)))).IsTrue();
        }
    }

    [Test]
    [Arguments(0, false)]
    [Arguments(1, false)]
    [Arguments(1, true)]
    [Arguments(2, false)]
    [Arguments(2, true)]
    public async Task Should_enclose_a_rational_mixed_body_under_rigid_motion_and_reversal(int placement, bool reversed)
    {
        var body = CreateRib(doubleRound: false);
        if (placement == 1)
            body = body.Transform(new(new(1000000, -2000000, 3000000), new(0, 1, 0), new(0, 0, 1), new(1, 0, 0)));
        if (placement == 2)
            body = body.Transform(TiltedPlacement).Translate(new(1000000, -2000000, 3000000));
        if (reversed)
        {
            var shells = body.Shells.ToArray().Select(shell => new BrepShell(shell.Region, shell.Faces.ToArray()
                .Select(side => side with { IsReversed = !side.IsReversed }).ToArray(), shell.WireEdges.ToArray(), shell.Vertex)).ToArray();
            body = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), body.Faces.ToArray(), shells,
                body.Regions.ToArray(), body.Tolerance);
        }
        var expected = (5760 + 20 * Math.PI) * (reversed ? -1 : 1);
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(expected);
        await Assert.That(enclosure.Sign).IsEqualTo(reversed ? BrepVolumeSign.Negative : BrepVolumeSign.Positive);
        await Assert.That(() => body.TryGetVolumeEnclosure(out _, new(canceled: true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_enclose_the_volume_after_an_axial_cap_is_displaced_from_its_original_edges()
    {
        var body = CreateRib(doubleRound: false);
        var faces = body.Faces.ToArray();
        const double axialGap = .125;
        var index = Array.FindIndex(faces, face => face.NurbsForm.ControlPoints.ToArray().All(point => point.Y == 20));
        var cap = faces[index];
        var delta = new Vector3d(0, axialGap, 0);
        var source = cap.NurbsForm;
        faces[index] = cap.Plane is { } plane
            ? new(new PlanarSurface3d(plane.Origin.Along(delta, 1), plane.AxisU, plane.AxisV), source.ActiveSurfaceBounds,
                cap.Loops.ToArray(), cap.FirstSideIsReversed)
            : new(new BSplineSurface(source.DegreeU, source.DegreeV, source.ControlPoints.ToArray()
                    .Select(point => point.Along(delta, 1)).ToArray(), source.KnotsU, source.KnotsV, source.Weights),
                cap.Loops.ToArray(), cap.FirstSideIsReversed);
        var shifted = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);

        var expected = (288 + Math.PI) * (20 + axialGap);
        await Assert.That(shifted.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(expected);
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.GapAllowance).IsGreaterThan(0);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_pair_a_round_edge_when_its_two_lifts_have_different_knots(bool tilted)
    {
        var source = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(CreateRib(doubleRound: false)));
        var round = new BrepFaceId(ReadRounds(source).Single());
        var edge = source.GetFaceEdgeIds(round).First(id => source.GetEdge(id).Curve is BSplineCurve { Degree: 2 });
        var loops = source.Loops.ToArray();
        var uses = source.GetRadialEdgeUses(edge).ToArray();
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            var loop = source.GetFace(use.Face).Loops[use.LoopIndex];
            var old = loops[loop.Index];
            var trims = Enumerable.Range(0, old.TrimCount).Select(old.GetTrim).ToArray();
            var trim = trims[use.TrimIndex];
            var parameters = trim.ParameterCurve!;
            var range = new ParameterInterval(parameters.DomainStart, parameters.DomainEnd);
            var spline = BrepCurveGeometry.ReadExactAffineSpline(parameters, range)!;
            var knot = range.Evaluate(i == 0 ? .25 : .6);
            trims[use.TrimIndex] = trim with { ParameterCurve = spline.InsertKnot(knot) };
            loops[loop.Index] = new(trims);
        }
        var body = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), loops, source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);
        if (tilted)
            body = body.Transform(TiltedPlacement);

        var expected = 5760 + 20 * Math.PI;
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(expected);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(expected);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_enclose_a_swept_half_circle_with_unequal_span_speeds(bool tilted)
    {
        const double knot = .31;
        var weight = Math.Sqrt(.5);
        var arc = new BSplineCurve(2, [new(2, 0, 0), new(2, 0, 2), new(0, 0, 2), new(-2, 0, 2), new(-2, 0, 0)],
            [0, 0, 0, knot, knot, 1, 1, 1], [1, weight, 1, weight, 1]);
        var body = BrepPrimitives.CreateExtrusion([arc, new LineSegment3d(arc.ControlPoints[^1], arc.ControlPoints[0])], new(0, 1, 0), 5);
        if (tilted)
            body = body.Transform(TiltedPlacement);
        var surface = body.Faces.ToArray().Single(face => !face.NurbsForm.Weights.IsEmpty).NurbsForm;
        await Assert.That(surface.KnotsU.Contains(knot) || surface.KnotsV.Contains(knot)).IsTrue();
        await Assert.That(body.TryGetVolumeEnclosure(out var enclosure)).IsTrue();
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(10 * Math.PI);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(10 * Math.PI);
    }

    private static int[] ReadRounds(Brep body) => Enumerable.Range(0, body.Faces.Length)
        .Where(i => body.GetFace(new(i)).Surface.RecognizeAnalyticSupport(1e-9) is CylinderSurface3d).ToArray();

    private static Brep CreateRib(bool doubleRound)
    {
        var horizontal = doubleRound ? new Vector3d(0, 1, 0) : new Vector3d(1, 0, 0);
        var vertical = new Vector3d(0, 0, 1);
        var curves = new List<ICurve3d>();
        var elevation = doubleRound ? 10 : 14;
        var width = doubleRound ? 3 : 2;
        var topEdge = doubleRound ? 19.25 : 20;
        AddLine(0, 0, 20, 0);
        AddLine(20, 0, 20, elevation);
        AddLine(20, elevation, width, elevation);
        AddLine(width, elevation, width, topEdge);
        if (doubleRound)
        {
            AddArc(2.25, 19.25, .75, 0, Math.PI / 2);
            AddLine(2.25, 20, .75, 20);
            AddArc(.75, 19.25, .75, Math.PI / 2, Math.PI);
            AddLine(0, 19.25, 0, 0);
        }
        else
        {
            AddArc(2, 18, 2, Math.PI / 2, Math.PI);
            AddLine(0, 18, 0, 0);
        }
        return BrepPrimitives.CreateExtrusion(curves.ToArray(), doubleRound ? new(1, 0, 0) : new(0, 1, 0),
            doubleRound ? 40 : 20);

        Point3d Point(double s, double z) => default(Point3d).Along(horizontal, s).Along(vertical, z);

        void AddLine(double a, double b, double c, double d) => curves.Add(new LineSegment3d(Point(a, b), Point(c, d)));

        void AddArc(double s, double z, double radius, double start, double end)
        {
            if (!Frame3d.TryCreate(Point(s, z), horizontal, vertical, out var frame))
                throw new InvalidOperationException("The rib profile requires a circular frame.");
            curves.Add(new CircularArc3d(new Circle3d(frame, radius), start, end));
        }
    }
}
