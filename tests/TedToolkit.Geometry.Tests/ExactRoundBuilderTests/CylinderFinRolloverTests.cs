// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the part and seam placement in solidcore-ops/tests/tangent_rollover.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class CylinderFinRolloverTests
{
    private const double CylinderRadius = 10;
    private const double FinThickness = .62;
    private const double FinHeight = 55;
    private const double Tolerance = 1e-6;

    /// <summary>Replays the rejected native retry through managed Record conversion and closed-solid validation.</summary>
    [Test]
    [Arguments("seam-93")]
    [Arguments("seam-94")]
    public async Task Should_reject_the_short_edge_in_the_native_retry_candidate(string key)
    {
        var (record, reference) = await SolidCoreReference.ReadRecord("fin_seam_transition",
            "TEDTOOLKIT_FIN_SEAM_TRANSITION_REFERENCE", key + "-candidate");
        var candidate = BrepConverter.ToKernel(SolidCoreBrepReference.Read(record), validateTopology: true);
        var native = reference[key + "-rejected-edge"];
        var edge = new BrepEdgeId((int)native[0]);
        var geometry = candidate.CheckEdgeGeometry(edge);

        await Assert.That(geometry.Issues.HasFlag(BrepEdgeGeometryIssues.ShorterThanTolerance)).IsTrue();
        await Assert.That(geometry.ApproximateLength!.Value).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(candidate.GetEdge(edge).Tolerance).IsEqualTo(native[2]).Within(1e-12);
        var check = candidate.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.EdgeShorterThanTolerance);
        await Assert.That(check.Edge).IsEqualTo(edge);
        await Assert.That(check.Volume).IsNull();
        await Assert.That(reference[key + "-retry"][6]).IsEqualTo(1d);
    }

    /// <summary>Compares the cylinder seam decision and final solid on either side of the retry transition.</summary>
    [Test]
    [Arguments("seam-90", -.62, .90)]
    [Arguments("seam-92", -.62, .92)]
    [Arguments("seam-925", -.62, .925)]
    [Arguments("seam-95", -.62, .95)]
    [Arguments("across-93", -.31, .93, 1e-5)]
    [Arguments("away-93", 2d, .93)]
    public async Task Should_match_the_pinned_fin_round_with_a_short_cap_contact(string key, double y, double radius,
        double areaTolerance = 5 * Tolerance)
    {
        var reference = await SolidCoreReference.ReadObservations("fin_seam_transition", "TEDTOOLKIT_FIN_SEAM_TRANSITION_REFERENCE");
        var native = reference[key + "-retry"];
        var body = CreateRootRoundedFin(y);
        var guide = FindGuide(body, y + .2, FinHeight);

        await Assert.That(body.PlanRoundChainSeamTurns([new(guide, radius)]).Length).IsEqualTo((int)native[0]);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, guide, radius, out var result, out _))
            .IsEqualTo(native[5] == 1);
        var top = reference[key + "-top"];
        await Compare(result!, top, areaTolerance: areaTolerance);
        await VerifyExchangeAndMesh(result!, top[4]);
    }

    /// <summary>Compares a refused seam retry and checks that the source solid and pick remain usable.</summary>
    [Test]
    [Arguments("seam-928", .928)]
    [Arguments("seam-93", .93)]
    [Arguments("seam-94", .94)]
    [Arguments("seam-955", .955)]
    public async Task Should_leave_the_fin_unchanged_when_the_retry_refuses_the_round(string key, double radius)
    {
        var reference = await SolidCoreReference.ReadObservations("fin_seam_transition", "TEDTOOLKIT_FIN_SEAM_TRANSITION_REFERENCE");
        var native = reference[key + "-retry"];
        var body = CreateRootRoundedFin(-.62);
        var guide = FindGuide(body, -.42, FinHeight);
        var volume = body.GetVolume(1e-9);

        await Assert.That(body.PlanRoundChainSeamTurns([new(guide, radius)]).Length).IsEqualTo((int)native[0]);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, guide, radius, out var result, out var face))
            .IsEqualTo(native[5] == 1);
        await Assert.That(result).IsNull();
        await Assert.That(face).IsEqualTo(default(BrepFaceId));
        await Assert.That(BitConverter.DoubleToInt64Bits(body.GetVolume(1e-9)) == BitConverter.DoubleToInt64Bits(volume))
            .IsEqualTo(native[7] == 1);
        await Assert.That(FindGuide(body, -.42, FinHeight)).IsEqualTo(guide);
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    /// <summary>Checks the coplanar and transverse contacts that build the fin before rounding.</summary>
    [Test]
    [Arguments("fin-at-seam", -.62)]
    [Arguments("fin-across-seam", -.31)]
    [Arguments("fin-away-from-seam", 2)]
    public async Task Should_combine_the_fin_with_the_cylinder_without_leaving_the_coplanar_cuts(string key, double y)
    {
        var reference = await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE");
        var body = CreateFin(y);
        await Compare(body, reference[key + "-union"]);

        var roots = new[] { FindGuide(body, y + FinThickness, 30), FindGuide(body, y, 30) };
        await Assert.That(roots[0] == roots[1]).IsFalse();
        await Assert.That(body.GetRadialEdgeUses(roots[0]).ToArray().Select(use => use.Face).Distinct().Count()).IsEqualTo(2);
        await Assert.That(body.GetRadialEdgeUses(roots[1]).ToArray().Select(use => use.Face).Distinct().Count()).IsEqualTo(2);
        await VerifyExchangeAndMesh(body, reference[key + "-union"][4]);
    }

    /// <summary>Compares the two cylindrical root rounds and the extended planar cap with SolidCore.</summary>
    [Test]
    [Arguments("fin-at-seam", -.62)]
    [Arguments("fin-across-seam", -.31)]
    [Arguments("fin-away-from-seam", 2)]
    public async Task Should_continue_both_root_rounds_up_to_the_extended_fin_cap(string key, double y)
    {
        var reference = await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE");
        var source = CreateFin(y);
        var roots = new[] { FindGuide(source, y + FinThickness, 30), FindGuide(source, y, 30) };

        var built = ExactRoundBuilder.TryInsertOpenRounds(source, roots, 1, out var body, out var rounds);

        await Assert.That(built).IsTrue();
        await Assert.That(rounds.Count).IsEqualTo(2);
        await Assert.That(rounds[0] == rounds[1]).IsFalse();
        var result = body!;
        await Compare(result, reference[key + "-roots"]);
        for (var i = 0; i < 2; i++)
        {
            var label = result.GetFace(rounds[i]).SurfaceLabel as CylinderFaceLabel;
            await Assert.That(label).IsNotNull();
            await Assert.That(label!.Radius).IsEqualTo(1d).Within(Tolerance);
            await Assert.That(label.Frame.Origin.Y).IsEqualTo(i == 0 ? y + FinThickness + 1 : y - 1).Within(Tolerance);
            var rails = result.GetFaceEdgeIds(rounds[i]).Where(edge => result.GetEdgeLength(edge) > 54).ToArray();
            await Assert.That(rails.Length).IsEqualTo(2);
            foreach (var rail in rails)
            {
                var angle = result.GetEdgeSeamNormalAngle(rail);
                await Assert.That(angle).IsNotNull();
                await Assert.That(angle!.Value).IsEqualTo(0d).Within(Tolerance);
            }
        }
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(reference[key + "-union"][4]).Within(Tolerance);
        await VerifyExchangeAndMesh(result, reference[key + "-roots"][4]);
    }

    /// <summary>Moves the seam into or out of a cutout that reaches the bottom rim and restores it after exchange.</summary>
    [Test]
    [Arguments("fin-at-seam", -.62, false)]
    [Arguments("fin-across-seam", -.31, false)]
    [Arguments("fin-away-from-seam", 2, false)]
    [Arguments("fin-across-seam", -.31, true)]
    public async Task Should_move_the_cylinder_seam_across_the_rim_cutout(string key, double y, bool swapAxes)
    {
        var reference = await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE");
        var source = CreateFin(y);
        var roots = new[] { FindGuide(source, y + FinThickness, 30), FindGuide(source, y, 30) };
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, roots, 1, out var rounded, out _)).IsTrue();
        var body = rounded!;
        var wall = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: CylinderRadius });
        if (swapAxes)
            body = BrepStitcher.FlipFaces(body, [wall]);
        var sine = (y + FinThickness / 2) / CylinderRadius;
        var ruling = y < 0 ? new Vector3d(-1, 0, 0) : new(Math.Sqrt(1 - sine * sine), sine, 0);

        await Assert.That(body.TryMoveCylindricalBandSeam(wall, ruling, out var shifted)).IsTrue();
        await Compare(shifted, reference[key + "-moved"], ruling);
        var shiftedLabel = (CylinderFaceLabel)shifted.GetFace(wall).SurfaceLabel!;
        await Assert.That(shiftedLabel.Frame.XAxis.Subtract(ruling).Length).IsLessThan(Tolerance);
        var shiftedGuidesAreJoined = FindGuide(shifted, y + .2, FinHeight) == FindGuide(shifted, y + .9, FinHeight);
        await Assert.That(shiftedGuidesAreJoined).IsEqualTo(y < 0);
        await VerifyExchangeAndMesh(shifted, reference[key + "-moved"][4]);

        var record = BrepConverter.ToRecordWithRadialUses(shifted);
        var portable = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(portable.TryMoveCylindricalBandSeam(wall, new(1, 0, 0), out var restored)).IsTrue();
        await Compare(restored, reference[key + "-restored"]);
        var restoredGuidesAreJoined = FindGuide(restored, y + .2, FinHeight) == FindGuide(restored, y + .9, FinHeight);
        await Assert.That(restoredGuidesAreJoined).IsEqualTo(y >= 0);
        await VerifyExchangeAndMesh(restored, reference[key + "-restored"][4]);
        await Compare(body, reference[key + "-roots"]);
    }

    /// <summary>Compares the prepared sections and the installed top round with SolidCore.</summary>
    [Test]
    [Arguments("fin-at-seam", -.62, 1d)]
    [Arguments("fin-across-seam", -.31, 1d)]
    [Arguments("fin-away-from-seam", 2d, 1d)]
    [Arguments("fin-at-seam-half", -.62, .5)]
    [Arguments("fin-at-seam-short", -.62, .85)]
    [Arguments("fin-across-seam-short", -.31, .85)]
    public async Task Should_trace_the_top_round_across_curved_and_planar_cliffs(string key, double y, double radius)
    {
        const double sectionTolerance = 1e-8;
        var reference = await SolidCoreReference.ReadObservations("whole_tangent_rollover",
            "TEDTOOLKIT_WHOLE_TANGENT_ROLLOVER_REFERENCE");
        var source = CreateFin(y);
        var roots = new[] { FindGuide(source, y + FinThickness, 30), FindGuide(source, y, 30) };
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, roots, 1, out var rounded, out _)).IsTrue();
        var body = rounded!;
        if (y < 0)
        {
            var wall = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
                .Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: CylinderRadius });
            await Assert.That(body.TryMoveCylindricalBandSeam(wall, new(-1, 0, 0), out body)).IsTrue();
        }
        var guide = FindGuide(body, y + .2, FinHeight);

        var prepared = ExactRoundBuilder.TryPrepareCircularCliffRound(body, guide, radius, sectionTolerance, out var round);

        await Assert.That(prepared).IsTrue();
        var result = round!;
        await Assert.That(result.Label.MajorRadius).IsEqualTo(CylinderRadius + radius).Within(Tolerance);
        await Assert.That(result.Label.MinorRadius).IsEqualTo(radius).Within(Tolerance);
        var native = reference[key + "-cliffs"];
        var ends = new[] { result.Start, result.End }.OrderBy(end => end.OnCylinder.Y).ToArray();
        for (var i = 0; i < ends.Length; i++)
        {
            var end = ends[i];
            var index = 10 * i;
            await Assert.That(end.OnCylinder.OffsetFrom(ReadPoint(index)).Length).IsLessThan(Tolerance);
            await Assert.That(end.OnRootBoundary.OffsetFrom(ReadPoint(index + 3)).Length).IsLessThan(Tolerance);
            await Assert.That(end.OnCap.OffsetFrom(ReadPoint(index + 6)).Length).IsLessThan(Tolerance);
            await Assert.That(end.Side is not null).IsEqualTo(native[index + 9] == 1);
            await CheckTrace(end.Root);
            if (end.Side is { } side)
            {
                await Assert.That(end.OnRootBoundary.OffsetFrom(side.Trace.Curve.Evaluate(side.Trace.Curve.DomainStart)).Length)
                    .IsLessThan(sectionTolerance);
                await CheckTrace(side);
            }
        }
        await CheckRail(result.CylinderRail, result.Start.OnCylinder, result.End.OnCylinder, CylinderRadius, FinHeight + radius);
        await CheckRail(result.CapRail, result.Start.OnCap, result.End.OnCap, CylinderRadius + radius, FinHeight);
        var sheet = result.Sheet;
        await Assert.That(sheet.CheckTopology()).IsEmpty();
        await Assert.That(sheet.Edges.Length).IsEqualTo(4 + ends.Count(end => end.Side is not null));
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.GetFace(new(0)).SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.OpenEdges).IsGreaterThan(0);

        var originalGuide = FindGuide(rounded!, y + .2, FinHeight);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(rounded!, originalGuide, radius, out var installed, out var roundFace)).IsTrue();
        await Assert.That(installed!.GetFace(roundFace).SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        var top = reference[key + "-top"];
        await Compare(installed, top, areaTolerance: 5 * Tolerance);
        await VerifyExchangeAndMesh(installed, top[4]);
        if (radius < 1)
        {
            await Assert.That(ends.All(end => end.Side is null)).IsTrue();
            var joints = reference[key + "-joints"];
            var from = new Point3d(CylinderRadius, 0, FinHeight + radius);
            var to = new Point3d(CylinderRadius + radius, 0, FinHeight);
            var seamRibs = installed.Edges.ToArray().Count(edge => edge.StartVertex is { } a && edge.EndVertex is { } b &&
                (At(a, from) && At(b, to) || At(a, to) && At(b, from)));
            var oldRoots = ends.Select(end => body.GetVertex(end.Corner).Point).ToArray();
            var oldVertices = installed.Vertices.ToArray().Count(vertex => oldRoots.Any(old => vertex.Point.OffsetFrom(old).Length <= Tolerance));
            await Assert.That(seamRibs).IsEqualTo((int)joints[0]);
            await Assert.That(oldVertices).IsEqualTo((int)joints[1]);
            var added = installed.GetVolume(1e-10) - rounded!.GetVolume(1e-10);
            await Assert.That(added).IsEqualTo(VolumeBetweenRootRounds(y, radius)).Within(2e-9);

            bool At(BrepVertexId id, Point3d point) => installed.GetVertex(id).Point.OffsetFrom(point).Length <= Tolerance;
        }

        Point3d ReadPoint(int index) => new(native[index], native[index + 1], native[index + 2]);

        async Task CheckTrace(ExactRoundBuilder.CircularCliffSection section)
        {
            var trace = section.Trace;
            await Assert.That(trace.FirstLiftDeviationBound).IsLessThan(sectionTolerance);
            await Assert.That(trace.SecondLiftDeviationBound).IsLessThan(sectionTolerance);
            var range = new ParameterInterval(trace.Curve.DomainStart, trace.Curve.DomainEnd);
            for (var i = 0; i <= 24; i++)
            {
                var at = range.Evaluate(i / 24d);
                var point = trace.Curve.Evaluate(at);
                var a = trace.FirstParameters.Evaluate(at);
                var b = trace.SecondParameters.Evaluate(at);
                await Assert.That(result.Surface.Evaluate(a.X, a.Y).OffsetFrom(point).Length).IsLessThan(sectionTolerance);
                await Assert.That(section.Support.Evaluate(b.X, b.Y).OffsetFrom(point).Length).IsLessThan(sectionTolerance);
            }
        }

        static async Task CheckRail(BSplineCurve rail, Point3d start, Point3d end, double radius, double height)
        {
            await Assert.That(rail.Evaluate(rail.DomainStart).OffsetFrom(start).Length).IsLessThan(Tolerance);
            await Assert.That(rail.Evaluate(rail.DomainEnd).OffsetFrom(end).Length).IsLessThan(Tolerance);
            var mid = rail.Evaluate(new ParameterInterval(rail.DomainStart, rail.DomainEnd).Midpoint);
            await Assert.That(double.Hypot(mid.X, mid.Y)).IsEqualTo(radius).Within(Tolerance);
            await Assert.That(mid.Z).IsEqualTo(height).Within(Tolerance);
        }
    }

    // The ring scales the angular span between the two root circles by the torus height.
    private static double VolumeBetweenRootRounds(double lowerSide, double radius)
    {
        const double rootCenterDistance = CylinderRadius + 1;
        var first = Math.Asin((lowerSide - 1) / rootCenterDistance);
        var last = Math.Asin((lowerSide + FinThickness + 1) / rootCenterDistance);
        const int intervals = 4000;
        var step = Math.PI / (2 * intervals);
        var sum = Slice(0) + Slice(Math.PI / 2);
        for (var i = 1; i < intervals; i++)
            sum += Slice(i * step) * (i % 2 == 0 ? 2 : 4);
        return sum * step / 3;

        double Slice(double phi)
        {
            var (sin, cos) = Math.SinCos(phi);
            var p = CylinderRadius + radius * (1 - sin);
            var halfChordSquared = (p - CylinderRadius) * (CylinderRadius + 2 - p) / (4 * p * rootCenterDistance);
            var delta = 2 * Math.Asin(Math.Sqrt(halfChordSquared));
            return radius * radius * (1 - cos) * p * (last - first - 2 * delta) * cos;
        }
    }

    private static async Task VerifyExchangeAndMesh(Brep body, double expectedVolume)
    {
        var check = body.CheckBrep(BrepValidationLevel.Full);
        if (!check.IsValid)
            throw new InvalidOperationException(string.Join(", ", check.Findings));
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(expectedVolume).Within(Tolerance);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.05)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
    }

    private static Brep CreateFin(double y)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, CylinderRadius, 75);
        var fin = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(9, y, 0)), 6, FinThickness, FinHeight);
        return Brep.Boolean(cylinder, fin, BrepBooleanOperation.Union);
    }

    private static Brep CreateRootRoundedFin(double y)
    {
        var source = CreateFin(y);
        var roots = new[] { FindGuide(source, y + FinThickness, 30), FindGuide(source, y, 30) };
        if (!ExactRoundBuilder.TryInsertOpenRounds(source, roots, 1, out var body, out _))
            throw new InvalidOperationException("The two root rounds could not be inserted.");
        return body;
    }

    private static BrepEdgeId FindGuide(Brep body, double y, double z)
    {
        var point = new Point3d(Math.Sqrt(CylinderRadius * CylinderRadius - y * y), y, z);
        return Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.ClosestPointOnEdge(id, point, Tolerance) is { Distance: <= Tolerance });
    }

    private static async Task Compare(Brep body, double[] native, Vector3d? seamDirection = null, double areaTolerance = Tolerance)
    {
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[5] == 1);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[3]).Within(areaTolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[4]).Within(Tolerance);
        var ruling = seamDirection ?? new(1, 0, 0);
        var seam = 0d;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var uses = body.GetRadialEdgeUses(id);
            var edge = body.GetEdge(id);
            if (uses.Length == 2 && uses[0].Face == uses[1].Face &&
                edge.StartVertex is { } start && edge.EndVertex is { } end &&
                OnRuling(body.GetVertex(start).Point) && OnRuling(body.GetVertex(end).Point))
                seam += body.GetEdgeLength(id, 1e-8);
        }
        await Assert.That(seam).IsEqualTo(native[6]).Within(Tolerance);

        bool OnRuling(Point3d point) =>
            double.Hypot(point.X - CylinderRadius * ruling.X, point.Y - CylinderRadius * ruling.Y) <= Tolerance;
    }
}
