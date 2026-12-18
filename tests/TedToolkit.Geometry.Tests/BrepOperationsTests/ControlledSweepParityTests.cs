// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/controlled_sweep.rs at 374713f0 through the portable Ops entry.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ControlledSweepParityTests
{
    private const double Length = 10;
    private static readonly Coordinate3 Normal = new(0, 0, 1);
    private static readonly SweepStationPath Up = new([new(new LineSegment3d(default, new(0, 0, Length)))]);

    /// <summary>Checks the native frustum law, including a guide whose distance grows from four to five.</summary>
    [Test]
    [Arguments(1d, false)]
    [Arguments(.5, false)]
    [Arguments(2d, false)]
    [Arguments(3d, false)]
    [Arguments(1.25, true)]
    public async Task Should_scale_the_square_along_the_straight_path(double scale, bool guided)
    {
        var options = guided
            ? new ControlledSweepOptionsRecord(Rails: [CurveConverter.ToRecord(new LineSegment3d(new(4, 0, 0), new(5, 0, Length)))])
            : new ControlledSweepOptionsRecord(EndScale: scale);
        var result = Sweep(Square(), options);
        var volume = ReadSolid(result).GetVolume(1e-10);
        var expected = 4 * Length * (1 + scale + scale * scale) / 3;
        await Assert.That(volume).IsEqualTo(expected).Within(1e-9 * expected);
    }

    /// <summary>Traces the caps and walls to the authored lines even after reordering and reversing a side.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_wall_sources_and_outward_caps(bool shuffled)
    {
        var profile = Square();
        if (shuffled)
        {
            (profile[0], profile[2]) = (profile[2], profile[0]);
            (profile[1], profile[3]) = (profile[3], profile[1]);
            var line = (LineSegment3d)profile[1];
            profile[1] = new LineSegment3d(line.End, line.Start);
        }
        var result = Sweep(profile, new());
        var body = ReadSolid(result);
        await Assert.That(body.Faces.Length).IsEqualTo(6);
        await Assert.That(result.Walls.Length).IsEqualTo(4);
        var start = result.StartCaps.Single();
        var end = result.EndCaps.Single();
        await Assert.That(Points(body, start).All(p => Math.Abs(p.Z) < 1e-12)).IsTrue();
        await Assert.That(Points(body, end).All(p => Math.Abs(p.Z - Length) < 1e-12)).IsTrue();
        var exterior = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region).IsExterior);
        foreach (var cap in new[] { start, end })
        {
            var reversed = exterior.Faces.ToArray().Single(side => side.Face == cap).IsReversed;
            var plane = body.GetFace(cap).Plane!;
            var outward = reversed ? -plane.Normal.Z : plane.Normal.Z;
            await Assert.That(outward).IsEqualTo(cap == start ? -1d : 1d).Within(1e-12);
        }
        for (var i = 0; i < profile.Length; i++)
        {
            var wall = result.Walls.Single(w => w.ProfileCurveIndex == i);
            var line = (LineSegment3d)profile[i];
            var points = Points(body, wall.Face);
            await Assert.That(Has(points, line.Start) && Has(points, line.End)).IsTrue();
            await Assert.That(Has(points, new(line.Start.X, line.Start.Y, Length))).IsTrue();
        }
    }

    /// <summary>Checks the quarter turn on each source wall so a symmetric end cap cannot hide a missing rotation.</summary>
    [Test]
    public async Task Should_turn_and_scale_each_corner_at_the_far_end()
    {
        var profile = Square();
        var result = Sweep(profile, new(TwistRadians: Math.PI / 2, EndScale: 2));
        var body = ReadSolid(result);
        var end = Points(body, result.EndCaps.Single());
        for (var i = 0; i < profile.Length; i++)
        {
            var line = (LineSegment3d)profile[i];
            var wall = result.Walls.Single(w => w.ProfileCurveIndex == i);
            var points = Points(body, wall.Face);
            foreach (var corner in new[] { line.Start, line.End })
            {
                var expected = new Point3d(-2 * corner.Y, 2 * corner.X, Length);
                await Assert.That(Has(end, expected)).IsTrue();
                await Assert.That(Has(points, expected)).IsTrue();
            }
        }
    }

    /// <summary>Replays the tool portion of opposite_twist_cuts for the interior triangle and the radius-six flute.</summary>
    [Test]
    [Arguments(30d, false)]
    [Arguments(343.8, false)]
    [Arguments(30d, true)]
    [Arguments(343.8, true)]
    public async Task Should_mirror_the_inner_corner_and_preserve_tool_volume(double degrees, bool touchesCylinder)
    {
        var profile = Flute(touchesCylinder, out var inner);
        var radians = degrees * (Math.PI / 180);
        var positive = await Measure(radians);
        var negative = await Measure(-radians);
        await Assert.That(positive.Angle * negative.Angle).IsLessThan(0d);
        await Assert.That(negative.Volume).IsEqualTo(positive.Volume).Within(1e-7 * positive.Volume);

        async Task<(double Angle, double Volume)> Measure(double twist)
        {
            var result = Sweep(profile, new(TwistRadians: twist));
            var tool = ReadSolid(result);
            await Assert.That(tool.IsManifoldSolid).IsTrue();
            await Assert.That(tool.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            var corner = Points(tool, result.EndCaps.Single()).Single(p => Math.Abs(double.Hypot(p.X, p.Y) - inner.X) < 1e-8);
            await Assert.That(Math.Abs(corner.Z - Length)).IsLessThan(1e-9);
            var angle = Math.Atan2(corner.Y, corner.X);
            await Assert.That(Math.Abs(Math.IEEERemainder(angle - twist, Math.Tau))).IsLessThan(1e-9);
            var volume = tool.GetVolume(1e-8);
            await Assert.That(volume).IsGreaterThan(0d);
            await Assert.That(volume).IsLessThan(Math.PI * 36 * Length);
            return (angle, volume);
        }
    }

    /// <summary>Checks the cylinder material left by both twists of the interior triangular tool.</summary>
    [Test]
    [Arguments(30d)]
    [Arguments(343.8)]
    public async Task Should_cut_equal_volumes_from_a_cylinder_with_opposite_interior_twists(double degrees)
    {
        var profile = Flute(touchesCylinder: false, out _);
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 6, Length));
        var radians = degrees * (Math.PI / 180);
        var positive = await Cut(radians);
        var negative = await Cut(-radians);
        // opposite_twist_cuts allows ten times the requested integration accuracy for two integrations.
        await Assert.That(negative).IsEqualTo(positive).Within(1e-7 * positive);

        async Task<double> Cut(double twist)
        {
            var swept = Sweep(profile, new(TwistRadians: twist));
            var record = BrepOperations.Boolean(cylinder, swept.Body, BrepBooleanOperation.Difference);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var cut = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(cut.IsManifoldSolid).IsTrue();
            await Assert.That(cut.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            var volume = cut.GetVolume(1e-8);
            const double stock = Math.PI * 36 * Length;
            await Assert.That(volume).IsGreaterThan(0d);
            await Assert.That(volume).IsLessThan(stock);
            // This profile is wholly inside the stock and spans its full height.
            var removed = ReadSolid(swept).GetVolume(1e-8);
            await Assert.That(volume + removed).IsEqualTo(stock).Within(1e-7 * stock);
            return volume;
        }
    }

    // opposite_axial_twists_cut_a_profile_touching_the_cylinder
    [Test]
    [Arguments(30d)]
    [Arguments(343.8)]
    public async Task Should_cut_equal_volumes_with_opposite_twists_touching_the_cylinder(double degrees,
        CancellationToken cancellationToken)
    {
        const double stock = Math.PI * 36 * Length;
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 6, Length));
        var profile = Flute(touchesCylinder: true, out _);
        var radians = degrees * (Math.PI / 180);
        var positive = await Cut(radians);
        var negative = await Cut(-radians);
        await Assert.That(negative.Tool).IsEqualTo(positive.Tool).Within(1e-7 * positive.Tool);
        await Assert.That(negative.Remaining).IsEqualTo(positive.Remaining).Within(1e-7 * positive.Remaining);

        async Task<(double Tool, double Remaining)> Cut(double twist)
        {
            var swept = Sweep(profile, new(TwistRadians: twist));
            var tool = ReadSolid(swept);
            await Assert.That(tool.IsManifoldSolid).IsTrue();
            await Assert.That(tool.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
            await Assert.That(tool.CheckOutwardSolid(cancellationToken: cancellationToken).Status)
                .IsEqualTo(BrepSolidCheckStatus.Outward);
            var removed = tool.GetVolume(1e-8);
            await Assert.That(removed).IsGreaterThan(0d);
            await Assert.That(removed).IsLessThan(stock);

            var cutter = swept.Body;
            if (degrees == 30 && twist > 0)
            {
                cutter = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(cutter))!;
                var replayed = BrepConverter.ToKernel(cutter, validateTopology: true);
                await Assert.That(replayed.CheckOutwardSolid(cancellationToken: cancellationToken).Status)
                    .IsEqualTo(BrepSolidCheckStatus.Outward);
                await Assert.That(() => BrepOperations.Boolean(cylinder, cutter, BrepBooleanOperation.Difference,
                    cancellationToken: new(true))).Throws<OperationCanceledException>();
            }
            var record = BrepOperations.Boolean(cylinder, cutter, BrepBooleanOperation.Difference,
                cancellationToken: cancellationToken);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var cut = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(cut.IsManifoldSolid).IsTrue();
            await Assert.That(cut.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
            await Assert.That(cut.CheckOutwardSolid(cancellationToken: cancellationToken).Status)
                .IsEqualTo(BrepSolidCheckStatus.Outward);
            if (degrees == 343.8 && twist > 0)
            {
                var reversed = BrepVolumeEnclosureTests.ReverseSides(cut);
                await Assert.That(reversed.CheckOutwardSolid(cancellationToken: cancellationToken).Status)
                    .IsEqualTo(BrepSolidCheckStatus.NegativeVolume);
            }
            var remaining = cut.GetVolume(1e-8);
            await Assert.That(remaining).IsGreaterThan(0d);
            await Assert.That(remaining).IsLessThan(stock);
            await Assert.That(remaining + removed).IsEqualTo(stock).Within(1e-7 * stock);
            return (removed, remaining);
        }
    }

    private static ICurve3d[] Flute(bool touchesCylinder, out Point3d inner)
    {
        const double halfAngle = Math.PI / 9;
        inner = new(touchesCylinder ? 4 : 1, 0, 0);
        var lower = touchesCylinder ? new Point3d(6 * Math.Cos(halfAngle), -6 * Math.Sin(halfAngle), 0) : new Point3d(2, -.5, 0);
        var upper = new Point3d(lower.X, -lower.Y, 0);
        return
        [
            new LineSegment3d(inner, lower),
            touchesCylinder
                ? new CircularArc3d(new(Frame3d.Identity, 6), -halfAngle, halfAngle).ToBSplineCurve()
                : new LineSegment3d(lower, upper),
            new LineSegment3d(upper, inner),
        ];
    }

    /// <summary>Distinguishes unsupported path constructions from laws refused by the SolidCraft limits.</summary>
    [Test]
    public async Task Should_name_unsupported_paths_and_refuse_out_of_range_laws()
    {
        var profile = Square().Select(CurveConverter.ToRecord).ToArray();
        var corner = new SweepStationPath([new(new LineSegment3d(default, new(0, 0, Length))),
            new(new LineSegment3d(new(0, 0, Length), new(Length, 0, Length)))]);
        var closed = new SweepStationPath([new(new SweepPathRotation(default, new(-20, 0, 0), new(0, 1, 0), Math.Tau))]);
        await Assert.That(() => BrepOperations.SweepControlled(profile, Normal, corner))
            .Throws<NotSupportedException>().WithMessageMatching("*corners*");
        await Assert.That(() => BrepOperations.SweepControlled(profile, Normal, closed))
            .Throws<NotSupportedException>().WithMessageMatching("*closed*");
        await Assert.That(() => BrepOperations.SweepControlled(profile, Normal, Up, new(TwistRadians: 5 * Math.Tau)))
            .Throws<ArgumentException>();
        foreach (var scale in new[] { .005, 200d })
            await Assert.That(() => BrepOperations.SweepControlled(profile, Normal, Up, new(EndScale: scale)))
                .Throws<ArgumentException>();
    }

    private static ControlledSweepRecordResult Sweep(ICurve3d[] profile, ControlledSweepOptionsRecord options) =>
        BrepOperations.SweepControlled(profile.Select(CurveConverter.ToRecord).ToArray(), Normal, Up, options);

    private static Brep ReadSolid(ControlledSweepRecordResult result)
    {
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(result.Body, validateTopology: true);
    }

    private static ICurve3d[] Square()
    {
        Point3d[] corners = [new(-1, -1, 0), new(1, -1, 0), new(1, 1, 0), new(-1, 1, 0)];
        return [.. Enumerable.Range(0, 4).Select(i => (ICurve3d)new LineSegment3d(corners[i], corners[(i + 1) % 4]))];
    }

    private static Point3d[] Points(Brep body, BrepFaceId face)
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
        return [.. ids.Select(id => body.GetVertex(id).Point)];
    }

    private static bool Has(Point3d[] points, Point3d target) => points.Any(p =>
        Math.Abs(p.X - target.X) < 1e-9 && Math.Abs(p.Y - target.Y) < 1e-9 && Math.Abs(p.Z - target.Z) < 1e-9);
}
