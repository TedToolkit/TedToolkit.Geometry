// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays sweep/stations.rs and the controlled sweep Ops tests.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ControlledSweepTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_transport_a_helix_and_tangent_line_with_twist_and_end_scale()
    {
        var native = await ReadNative();
        var height = 1 + 1.25 * Math.PI / 2;
        var path = new SweepStationPath([new(new SweepPathRotation(new(3, 0, 1), default, Z, Math.PI / 2), 1.25),
            new(new LineSegment3d(new(0, 3, height), new(-6, 3, height + 2.5)))]);
        var options = new SweepStationOptions(TwistRadians: -.8, EndScale: .65);
        await Assert.That(path.CornerFractions.IsEmpty).IsTrue();
        await Assert.That(path.IsClosed).IsFalse();
        var join = path.JointFractions.Single();
        var samples = path.GetStations(Z, Requests(1, 0, .2, join, .7), options);
        await CompareStations(samples, native["control-helix"]);
        await CompareNumbers(path.GetSkinFractions(options), native["control-helix-grid"]);
        await Assert.That(samples[0].GetPlacement(path.Start).Transform(path.Start).OffsetFrom(path.End).Length)
            .IsEqualTo(0d).Within(1e-11);
    }

    [Test]
    [Arguments("control-parallel", 1)]
    [Arguments("control-upright", 2)]
    public async Task Should_keep_parallel_or_use_the_projected_up_direction(string key, int transport)
    {
        var native = (await ReadNative())[key];
        var path = new SweepStationPath([new(new SweepPathRotation(default, new(-8, 0, 0), new(0, -1, 0), 1.1))]);
        var options = new SweepStationOptions((SweepTransport)transport, new(1, 1, 0), .3, 1.8,
            MinimumCrossingRadians: .2, MinimumAcross: .1);
        await CompareStations(path.GetStations(Z, Requests(0, .37, .9, 1), options), native);
        await Assert.That(() => path.GetStations(Z, Requests(1), options with
        {
            Transport = SweepTransport.Translate, MinimumCrossingRadians = .8,
        })).Throws<ArgumentException>();
        await Assert.That(() => path.GetStations(Z, Requests(0), options with
        {
            Transport = SweepTransport.Upright, UpDirection = Z,
        })).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_distinguish_the_mitre_from_the_departing_piece_at_the_same_fraction()
    {
        var native = await ReadNative();
        var path = CornerPath();
        var at = path.CornerFractions.Single();
        var samples = path.GetStations(Z, [SweepStationRequest.At(at - 1e-7), SweepStationRequest.AtCorner(0),
            SweepStationRequest.At(at), SweepStationRequest.At(1)]);
        await CompareStations(samples, native["control-corner"]);
        await CompareNumbers(path.GetSkinFractions(), native["control-corner-grid"]);
        await Assert.That(samples[1].Origin).IsEqualTo(samples[2].Origin);
        await Assert.That(samples[1].LinearMap).IsNotEqualTo(samples[2].LinearMap);
        await Assert.That(samples[1].Fraction).IsEqualTo(samples[2].Fraction);
        await Assert.That(() => path.GetStations(Z, [SweepStationRequest.AtCorner(1)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => path.GetStations(Z, Requests(double.NaN))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("control-one-guide", false)]
    [Arguments("control-two-guides", true)]
    public async Task Should_follow_guide_chords_and_move_the_first_anchor_of_a_rail_pair(string key, bool useTwo)
    {
        var native = await ReadNative();
        var a = new LineSegment3d(new(2, 0, 0), new(4, 1, 10 + 2e-10));
        var b = new LineSegment3d(new(6, 0, 0), new(10, 3, 10));
        var laws = useTwo ? new SweepStationOptions(Rails: [a, b], RailFit: RailFit.Stretch)
            : new SweepStationOptions(Rails: [a]);
        var path = StraightPath();
        var samples = path.GetStations(Z, Requests(0, .3, 1), laws);
        await CompareStations(samples, native[key]);
        var end = samples[^1].GetPlacement(path.Start);
        if (useTwo)
            await Assert.That(end.Transform(a.Start).OffsetFrom(a.End).Length).IsEqualTo(0d).Within(1e-11);
        else
            await Assert.That(end.Transform(a.Start).OffsetFrom(new(4, 1, 10)).Length).IsEqualTo(0d).Within(1e-11);
        await Assert.That(native["control-rail-corner"][0]).IsEqualTo(1d);
        await Assert.That(() => CornerPath().GetStations(Z, [SweepStationRequest.AtCorner(0)], laws)).Throws<NotSupportedException>();
        await Assert.That(() => path.GetStations(Z, Requests(.5), laws with { TwistRadians = .1 })).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("control-frustum", false)]
    [Arguments("control-railed-body", true)]
    public async Task Should_sweep_a_solid_and_trace_each_wall_to_a_shuffled_profile(string key, bool useRail)
    {
        var native = (await ReadNative())[key];
        var profile = Square(shuffled: true);
        var options = useRail ? new ControlledSweepOptionsRecord(Rails:
            [CurveConverter.ToRecord(new LineSegment3d(new(4, 0, 0), new(5, 0, 10)))]) : new(EndScale: 2);
        var outcome = BrepOperations.SweepControlled(profile.Select(CurveConverter.ToRecord).ToArray(), new(0, 0, 1),
            StraightPath(), options);
        outcome.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(outcome.Body, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(outcome.StationCount).IsEqualTo(17);
        var observations = new List<double>
        {
            body.GetVolume(1e-8), body.GetSurfaceArea(1e-8), body.Faces.Length, outcome.StartCaps.Length,
            outcome.EndCaps.Length, outcome.Walls.Length,
        };
        foreach (var wall in outcome.Walls.OrderBy(wall => wall.ProfileCurveIndex))
        {
            var points = FacePoints(body, wall.Face);
            var curve = (LineSegment3d)profile[wall.ProfileCurveIndex];
            observations.Add(HasPoint(points, curve.Start) && HasPoint(points, curve.End) ? 1 : 0);
        }
        await CompareNumbers(observations, native, 1e-6);
        await Assert.That(FacePoints(body, outcome.StartCaps.Single()).All(p => Math.Abs(p.Z) < 1e-10)).IsTrue();
        await Assert.That(FacePoints(body, outcome.EndCaps.Single()).All(p => Math.Abs(p.Z - 10) < 1e-10)).IsTrue();
    }

    [Test]
    public async Task Should_end_the_capped_sweep_with_the_requested_twist_and_scale()
    {
        var native = (await ReadNative())["control-twisted-end"];
        var swept = BrepPrimitives.CreateControlledSweep(Square(shuffled: true), Z, StraightPath(),
            new(TwistRadians: Math.PI / 2, EndScale: 2));
        var end = FacePoints(swept.Body, swept.EndCaps.Single());
        await Assert.That(end.Length * 3).IsEqualTo(native.Length);
        for (var i = 0; i < native.Length; i += 3)
            await Assert.That(HasPoint(end, new(native[i], native[i + 1], native[i + 2]))).IsTrue();
        await Assert.That(swept.StationCount).IsEqualTo(91);
    }

    [Test]
    public async Task Should_trace_both_sides_of_a_kink_to_one_input_curve()
    {
        var native = (await ReadNative())["control-profile-kink"];
        ICurve3d[] profile = [new BSplineCurve(1, [new(-1, -1, 0), new(1, -1, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]),
            new LineSegment3d(new(1, 1, 0), new(-1, 1, 0)), new LineSegment3d(new(-1, 1, 0), new(-1, -1, 0))];
        var made = BrepPrimitives.CreateControlledSweep(profile, Z, StraightPath());
        await Assert.That(made.Body.IsManifoldSolid).IsTrue();
        await CompareNumbers([made.Body.GetVolume(1e-8), .. made.Walls.Select(wall => (double)wall.ProfileCurveIndex).Order()],
            native, 1e-8);
    }

    [Test]
    [Arguments("control-arc-body", false)]
    [Arguments("control-helix-body", true)]
    public async Task Should_cap_a_curved_path_and_match_native_mass_properties(string key, bool helix)
    {
        var native = (await ReadNative())[key];
        var normal = Z;
        var profile = Square(shuffled: true);
        SweepStationPath path;
        if (helix)
        {
            var x = new Vector3d(1, 0, 0);
            var start = new Point3d(8, 0, 0);
            normal = new Vector3d(0, 8, 2).Divide(Math.Sqrt(68));
            var y = normal.Cross(x);
            Point3d[] corners = [start.Along(x, -1).Along(y, -1), start.Along(x, 1).Along(y, -1),
                start.Along(x, 1).Along(y, 1), start.Along(x, -1).Along(y, 1)];
            profile = Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % 4])).ToArray();
            path = new([new(new SweepPathRotation(start, default, Z, .6), 2)]);
        }
        else
            path = new([new(new SweepPathRotation(default, new(-20, 0, 0), new(0, -1, 0), .8))]);
        var result = BrepPrimitives.CreateControlledSweep(profile, normal, path);
        var record = BrepConverter.ToRecordWithRadialUses(result.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await LoftEndTangentTests.CompareBody(body, native, 3e-6);
        var finalCenter = FacePoints(body, result.EndCaps.Single()).Select(p => p.OffsetFrom(default))
            .Aggregate(default(Vector3d), (sum, point) => sum.Add(point)).Scale(.25).AsPoint();
        await Assert.That(finalCenter.OffsetFrom(path.End).Length).IsEqualTo(0d).Within(1e-9);
    }

    [Test]
    public async Task Should_keep_the_shell_builder_limits_separate_from_station_placement()
    {
        var native = (await ReadNative())["control-body-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        var profile = Square(shuffled: false);
        var closed = new SweepStationPath([new(new SweepPathRotation(default, new(-20, 0, 0), new(0, 1, 0), Math.Tau))]);
        await Assert.That(closed.IsClosed).IsTrue();
        await Assert.That(() => BrepPrimitives.CreateControlledSweep(profile, Z, closed)).Throws<NotSupportedException>();
        await Assert.That(() => BrepPrimitives.CreateControlledSweep(profile, Z, CornerPath())).Throws<NotSupportedException>();
        await Assert.That(() => BrepPrimitives.CreateControlledSweep(profile, Z, StraightPath(), new(TwistRadians: 5 * Math.Tau))).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateControlledSweep(profile, Z, StraightPath(), new(EndScale: 101))).Throws<ArgumentException>();
        await Assert.That(StraightPath().GetStations(Z, Requests(1), new(TwistRadians: 5 * Math.Tau, EndScale: 101))[0]
            .LinearMap.XAxis.Length).IsEqualTo(101d).Within(1e-10);
    }

    private static SweepStationPath StraightPath() => new([new(new LineSegment3d(default, new(0, 0, 10)))]);

    private static SweepStationPath CornerPath() => new([new(new LineSegment3d(default, new(0, 0, 4))),
        new(new LineSegment3d(new(0, 0, 4), new(3, 0, 4)))]);

    private static SweepStationRequest[] Requests(params double[] fractions) => Array.ConvertAll(fractions, SweepStationRequest.At);

    private static ICurve3d[] Square(bool shuffled)
    {
        Point3d[] corners = [new(-1, -1, 0), new(1, -1, 0), new(1, 1, 0), new(-1, 1, 0)];
        var lines = Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % 4])).ToArray();
        if (shuffled)
        {
            (lines[0], lines[2]) = (lines[2], lines[0]);
            lines[1] = new LineSegment3d(corners[2], corners[1]);
        }
        return lines;
    }

    private static Point3d[] FacePoints(Brep body, BrepFaceId face)
    {
        var ids = new HashSet<BrepVertexId>();
        foreach (var loop in body.GetFace(face).Loops)
        foreach (var use in body.GetLoop(loop).Edges)
        {
            var edge = body.GetEdge(use.Edge);
            if (edge.StartVertex is { } start)
                ids.Add(start);
            if (edge.EndVertex is { } end)
                ids.Add(end);
        }
        return ids.Select(id => body.GetVertex(id).Point).ToArray();
    }

    private static bool HasPoint(Point3d[] points, Point3d point) => points.Any(p => p.OffsetFrom(point).Length < 1e-9);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");

    private static Task CompareStations(ImmutableArray<SweepStation> stations, double[] native) =>
        CompareNumbers(stations.SelectMany(s => new[] { s.Origin.OffsetFrom(default), s.LinearMap.XAxis, s.LinearMap.YAxis, s.LinearMap.ZAxis })
            .SelectMany(vector => new[] { vector.X, vector.Y, vector.Z }).ToArray(), native);

    private static async Task CompareNumbers(IReadOnlyList<double> actual, double[] native, double tolerance = 1e-11)
    {
        await Assert.That(actual.Count).IsEqualTo(native.Length);
        for (var i = 0; i < native.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[i]).Within(tolerance);
    }
}
