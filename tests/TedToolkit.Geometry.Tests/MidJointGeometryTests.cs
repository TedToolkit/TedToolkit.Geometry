using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MidJointGeometryTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly OutwardPlaneRecord Floor = new(new(0, 0, 2), Z);
    private static readonly MidJointLineRecord ZAxis = new(default, Z);
    private static readonly OutwardPlaneRecord Front = new(new(5, 1, 3), Y);
    private static readonly OutwardPlaneRecord Side = new(new(1, -4, 9), new(2, 0, 0));
    private static readonly Coordinate3[] Leg = [new(2, 1, 0), new(40, 1, 0), new(40, 1, 20), new(2, 1, 20)];

    [Test]
    public async Task Should_match_directed_plane_meeting_and_the_closest_point_even_near_parallel()
    {
        var native = await ReadNative();
        var line = MidJointOperations.IntersectPlanes(Front, Side)!.Value;
        await SplineSpaceTests.Match([.. Values(line.Point), .. Values(line.Direction)], native["planes"], "directed plane intersection");
        var almostParallel = new OutwardPlaneRecord(X, new(1, Math.ScaleB(1, -27), 0));
        var near = MidJointOperations.IntersectPlanes(new(X, X), almostParallel, new(1e-5, 0))!.Value;
        await SplineSpaceTests.Match([.. Values(near.Point), .. Values(near.Direction),
            Flag(MidJointOperations.IntersectPlanes(Side, almostParallel) is null)], native["near-parallel"], "near parallel");
        await SplineSpaceTests.Match([
            Flag(MidJointOperations.IntersectPlanes(Side, new(new(8, 0, 0), new(-1, 0, 0))) is null),
            Refused(() => MidJointOperations.IntersectPlanes(Side, default)),
            Refused(() => MidJointOperations.IntersectPlanes(Side, new(new(double.NaN, 0, 0), Z))),
            Flag(MidJointOperations.IntersectPlanes(new(new(double.MaxValue, double.MaxValue, 0), new(1, 1, 0)), new(default, Z)) is null),
        ], native["plane-refusals"], "plane refusals");
    }

    [Test]
    public async Task Should_match_native_polygon_growth_shrinkage_and_angular_or_zone_refusals()
    {
        var native = await ReadNative();
        var seam = MidJointOperations.IntersectPlanes(Front, Side)!.Value;
        var grown = MidJointOperations.MoveEdgeOntoLine(Leg, 3, seam)!.Value;
        var shrunk = MidJointOperations.MoveEdgeOntoLine(Leg, 3, new(new(3, 1, 0), new(0, 0, 8)))!.Value;
        await SplineSpaceTests.Match([.. grown.SelectMany(Values)], native["extend-edge"], "polygon extension");
        await SplineSpaceTests.Match([.. shrunk.SelectMany(Values)], native["trim-edge"], "polygon trimming");
        Coordinate3[] flat = [default, X, new(1, 1, 0), new(-1, 0, 0)];
        Coordinate3[] collapsed = [Leg[0], Leg[1], Leg[2], Leg[0]];
        await SplineSpaceTests.Match([
            Flag(MidJointOperations.MoveEdgeOntoLine(Leg, 0, seam) is null),
            Flag(MidJointOperations.MoveEdgeOntoLine(flat, 0, new(new(0, .5, 0), X)) is null),
            Refused(() => MidJointOperations.MoveEdgeOntoLine(Leg, 3, seam with { Point = new(1, 2, 0) })),
            Refused(() => MidJointOperations.MoveEdgeOntoLine(Leg, -1, seam)),
            Refused(() => MidJointOperations.MoveEdgeOntoLine(collapsed, 3, seam)),
            Refused(() => MidJointOperations.MoveEdgeOntoLine(Leg.AsSpan(0, 2), 0, seam)),
            Refused(() => MidJointOperations.MoveEdgeOntoLine(new Coordinate3[100_001], 0, seam)),
        ], native["edge-refusals"], "edge movement refusals");
    }

    [Test]
    [Arguments("square-section")]
    [Arguments("skew-section")]
    [Arguments("near-square")]
    [Arguments("near-square-wide")]
    [Arguments("near-axial")]
    [Arguments("axial")]
    [Arguments("tangent")]
    [Arguments("clear")]
    [Arguments("huge-circle")]
    [Arguments("huge-axial")]
    public async Task Should_match_portable_cylinder_sections_and_flags(string key)
    {
        var native = await ReadNative();
        var axis = key == "square-section" ? ZAxis with { Point = new(1, -2, -90) } : ZAxis;
        var radius = key.StartsWith("huge", StringComparison.Ordinal) ? 1e155 : key == "near-square-wide" ? 900 : 9;
        OutwardPlaneRecord plane = key switch
        {
            "skew-section" => Floor with { Normal = new(1, 0, 2) },
            "near-square" or "near-square-wide" => Floor with { Normal = new(0, 1e-7, 1) },
            "near-axial" => new(default, new(1, 0, 1.01e-12)),
            "axial" => new(new(3, 0, 0), X),
            "tangent" => new(new(9 + 5e-6, 0, 0), X),
            "clear" => new(new(9 + 2e-5, 0, 0), X),
            "huge-axial" => new(default, X),
            _ => Floor,
        };
        var section = MidJointOperations.IntersectCylinder(plane, axis, radius);
        var reloaded = JsonSerializer.Deserialize<MidJointCylinderSectionRecord>(JsonSerializer.Serialize(section));
        double[] actual = reloaded switch
        {
            null => [0],
            MidJointCylinderSectionRecord.Ellipse ellipse => [2, Flag(ellipse.IsSquare), Flag(ellipse.IsTilted),
                .. Values(ellipse.Curve.Center), .. Values(ellipse.Curve.Major), .. Values(ellipse.Curve.Minor)],
            MidJointCylinderSectionRecord.Lines lines => [1, lines.Curves.Length,
                .. lines.Curves.SelectMany(line => Values(line.Point).Concat(Values(line.Direction)))],
            _ => throw new InvalidOperationException("Unexpected cylinder section."),
        };
        await SplineSpaceTests.Match(actual, native[key], key);
        if (section is MidJointCylinderSectionRecord.Ellipse exact)
        {
            var centerHeight = new Point3d(exact.Curve.Center.X, exact.Curve.Center.Y, exact.Curve.Center.Z)
                .OffsetFrom(new(plane.Point.X, plane.Point.Y, plane.Point.Z))
                .Dot(new(plane.Normal.X, plane.Normal.Y, plane.Normal.Z));
            await Assert.That(Math.Abs(centerHeight)).IsLessThanOrEqualTo(1e-5);
        }
    }

    [Test]
    public async Task Should_match_refusals_of_unplaceable_or_invalid_cylinder_sections()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Refused(() => MidJointOperations.IntersectCylinder(new(Z, Z), new(new(0, 0, -1e16), Z), 9)),
            Refused(() => MidJointOperations.IntersectCylinder(Floor, default, 9)),
            Refused(() => MidJointOperations.IntersectCylinder(Floor, ZAxis, 0)),
            Refused(() => MidJointOperations.IntersectCylinder(new(default, new(1, 0, 2e-12)), ZAxis, 1e308)),
        ], native["section-refusals"], "cylinder section refusals");
    }

    [Test]
    public async Task Should_match_ellipse_controls_orientation_and_fail_when_the_projected_area_disappears()
    {
        var native = await ReadNative();
        var frame = new FrameRecord(new(1, 3, 0), X, Y);
        var ellipse = new MidJointEllipseRecord(new(4, -2, 7), new(3, 0, 2), new(0, -2, 0));
        var far = new Coordinate3(Math.ScaleB(1, 54), 0, 0);
        var circle = new MidJointEllipseRecord(far, X, Y);
        var quarters = MidJointOperations.ReadEllipse(frame, ellipse);
        await SplineSpaceTests.Match([.. quarters.SelectMany(ConicValues)], native["ellipse-quarters"], "counterclockwise conics");
        await SplineSpaceTests.Match([.. MidJointOperations.ReadEllipse(new(far, X, Y), circle).SelectMany(ConicValues)],
            native["far-quarters"], "quarters in remote local coordinates");
        await SplineSpaceTests.Match([
            Refused(() => MidJointOperations.ReadEllipse(frame, ellipse with { Minor = Z })),
            Refused(() => MidJointOperations.ReadEllipse(new(default, X, Y), circle)),
        ], native["ellipse-refusals"], "lost ellipse area");

        var first = (ProfileConic)PlanarProfileConverter.ToKernel(quarters[0]);
        var point = first.Evaluate(.5);
        var normalized = Math.Pow((point.X - 3) / 3, 2) + Math.Pow((point.Y + 5) / 2, 2);
        await Assert.That(normalized).IsEqualTo(1).Within(1e-12);
    }

    [Test]
    public async Task Should_match_signed_axis_travel_and_radial_projection_from_far_along_the_axis()
    {
        var native = await ReadNative();
        var high = new OutwardPlaneRecord(new(0, 0, 1e308), Z);
        await SplineSpaceTests.Match([
            MidJointOperations.DistanceAlongAxisToPlane(Floor, new(3, 0, -8), new(0, 0, 4))!.Value,
            MidJointOperations.DistanceAlongAxisToPlane(Floor, new(3, 0, -8), new(0, 0, -4))!.Value,
            Flag(MidJointOperations.DistanceAlongAxisToPlane(Floor, default, new(1, 0, .005)) is null),
            Refused(() => MidJointOperations.DistanceAlongAxisToPlane(high, new(0, 0, -1e308), Z)),
            MidJointOperations.DistanceAlongAxisToPlane(high, default, Z)!.Value,
        ], native["axial-travel"], "signed travel to plane");
        var point = new Coordinate3(3, 4, 2);
        await SplineSpaceTests.Match([
            .. Values(MidJointOperations.ProjectRadiallyToCylinder(ZAxis, 10, point)),
            .. Values(MidJointOperations.ProjectRadiallyToCylinder(ZAxis with { Point = new(0, 0, 1e20) }, 10, point)),
            Refused(() => MidJointOperations.ProjectRadiallyToCylinder(ZAxis, 10, new(0, 0, 2))),
            Refused(() => MidJointOperations.ProjectRadiallyToCylinder(ZAxis, -1, point)),
        ], native["radial-projection"], "radial projection");
    }

    [Test]
    public async Task Should_match_whole_circle_rim_bounds_and_exclude_seams()
    {
        var native = await ReadNative();
        var ground = new OutwardPlaneRecord(default, Z);
        const double third = 1d / 3;
        var x = new Coordinate3(2 * third, third, 2 * third);
        var y = new Coordinate3(-2 * third, 2 * third, third);
        var flat = Edge(X, Y, 1);
        var tilted = Edge(x, y, 1);
        var kernelGround = new Plane3d(default, new(0, 0, 1));
        await SplineSpaceTests.Match([
            Flag(MidJointOperations.HasCircularRimOnPlane(Sheet(flat), ground, 0)),
            Flag(MidJointOperations.HasCircularRimOnPlane(Sheet(Edge(X, Y, 2)), ground, 0)),
            Flag(MidJointOperations.HasCircularRimOnPlane(Sheet(tilted), ground, .72)),
            Flag(MidJointOperations.HasCircularRimOnPlane(Sheet(tilted), ground, .75)),
            Flag(MidJointOperations.HasCircularRimOnPlane(Sheet(tilted, flat), ground, .72)),
            Refused(() => MidJointOperations.HasCircularRimOnPlane(Sheet(tilted), ground, double.NaN)),
            MidJointGeometry3d.GetCirclePlaneDeviation(kernelGround, new(5, -3, .01),
                new(x.X, x.Y, x.Z), new(y.X, y.Y, y.Z), 9),
            Flag(MidJointGeometry3d.IsCircleOnPlane(kernelGround, default, new(1, 0, 0), new(0, 1, 0), 0, 0)),
            Refused(() => MidJointGeometry3d.GetCirclePlaneDeviation(kernelGround, default, new(1, 0, 0), new(1, 0, 0), 1)),
        ], native["rims"], "whole supporting circle");

        var trim = new TrimRecord(0, null, false, new SegmentRecord(default, X));
        var legacy = Sheet(flat with { Uses = null }) with { Loops = [new([trim])] };
        await Assert.That(MidJointOperations.HasCircularRimOnPlane(legacy, ground, 0)).IsTrue();
        await Assert.That(MidJointOperations.HasCircularRimOnPlane(legacy with { Loops = [new([trim, trim])] }, ground, 0)).IsFalse();
    }

    [Test]
    [Arguments("join-plate")]
    [Arguments("join-retain-filled")]
    [Arguments("join-floor")]
    [Arguments("join-floors")]
    [Arguments("join-partial")]
    [Arguments("join-empty")]
    public async Task Should_match_circle_joint_material_holes_remaining_fill_and_joint_order(string key)
    {
        var native = await ReadNative();
        var end = new Coordinate2(19, 0);
        var far = new Coordinate2(100, 0);
        var tube = new MidJointCircleRecord(default, 9, 8, 10);
        var cup = new MidJointCircleRecord(default, 19, 18, 20);
        var foot = Disk(default, 10, Hole(default, 8));
        var plate = Square(30, Hole(default, 8));
        var result = key switch
        {
            "join-plate" => MidJointOperations.JoinOnCircles([plate], [foot], 123, [tube], 1e-6),
            "join-retain-filled" => MidJointOperations.JoinOnCircles([plate], [foot, Disk(new(20, 0), 2)], 123, [tube], 1e-6),
            "join-floor" => MidJointOperations.JoinOnCircles([Disk(default, 18, Hole(new(8, 0), 2))], [], 0, [cup], 1e-6),
            "join-floors" => MidJointOperations.JoinOnCircles([Disk(default, 18), Disk(far, 18)], [], 0, [cup, cup with { Center = far }], 1e-6),
            "join-partial" => MidJointOperations.JoinOnCircles([Square(30, Hole(end, 8))], [], 5,
                [tube with { Center = end }, tube with { Center = far }], 1e-6),
            "join-empty" => MidJointOperations.JoinOnCircles([], [], 5, [tube], 1e-6),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var geometry = result.Shared.Select(PlanarProfileConverter.ToKernel).ToArray();
        await SplineSpaceTests.Match([result.Shared.Length, result.Shared.Sum(region => region.Holes.Length),
            MidJointGeometry3d.GetRegionsArea(geometry).Value, result.FilledOver, result.Joined.Length, result.Partial.Length,
            .. result.Joined.Concat(result.Partial).Select(index => (double)index)], native[key], key);
        if (key == "join-floor")
            await Assert.That(result.Shared[0].Holes[0].Segments.All(segment => segment is ProfileArcRecord { Radius: 2 })).IsTrue();
    }

    [Test]
    [Arguments("joint-on-inner-radius", 18d)]
    [Arguments("joint-on-outer-radius", 20d)]
    public async Task Should_match_circle_joint_radii_at_the_wall_bounds(string key, double radius)
    {
        var native = await ReadNative();
        double[] values;
        try
        {
            var floor = Disk(default, 18);
            var joint = MidJointOperations.JoinOnCircles([floor], [], 0, [new(default, radius, 18, 20)], 1e-6);
            var shape = joint.Shared.Select(PlanarProfileConverter.ToKernel).ToArray();
            values = [1, joint.Joined.Length, MidJointGeometry3d.GetRegionsArea(shape).Value];
        }
        catch (Exception error) when (error is ArgumentException or NotSupportedException)
        {
            values = [0];
        }
        await SplineSpaceTests.Match(values, native[key], key);
    }

    [Test]
    public async Task Should_match_band_areas_winding_coverage_allowance_and_circle_refusal()
    {
        var native = await ReadNative();
        var tube = new MidJointCircle(default, 9, 8, 10);
        var bands = MidJointGeometry3d.CreateCircleBands(tube);
        var smallBore = MidJointGeometry3d.CreateCircleBands(new(default, 2, 1, 4));
        PlanarProfileRegion[] shapes = [bands.OuterDisk, bands.JointDisk, bands.InnerDisk, bands.Rim,
            bands.Foot, bands.Outside, bands.Inside, smallBore.Inside];
        await SplineSpaceTests.Match([.. shapes.SelectMany(shape => new[] {
            MidJointGeometry3d.GetRegionsArea([shape]).Value, shape.Outer.GetSignedArea().Value,
            shape.Holes.IsEmpty ? 0 : shape.Holes[0].GetSignedArea().Value,
        })], native["bands"], "exact oriented bands");
        PlanarProfileRegion Short(double d) => PlanarProfileConverter.ToKernel(Disk(default, 12 - d, Hole(default, 10)));
        var sliver = PlanarProfileConverter.ToKernel(Square(.5e-7));
        double Covers(ReadOnlySpan<PlanarProfileRegion> touched, double tol) =>
            (int)MidJointGeometry3d.ClassifyBandCoverage(touched, bands.Outside, tol);
        await SplineSpaceTests.Match([
            Covers([], 1e-6), Covers([sliver], 1e-6), Covers([Short(1)], 1e-6),
            Covers([Short(1.7e-6)], 1e-6), Covers([Short(2e-6)], 1e-6),
            Covers([Short(1.7e-7)], 1e-7), Covers([Short(2e-7)], 1e-7),
            MidJointGeometry3d.GetRemainingArea([sliver], 1e-6), MidJointGeometry3d.GetRemainingArea([bands.OuterDisk], 1e-6),
        ], native["band-coverage"], "perimeter allowance");
        await SplineSpaceTests.Match([Refused(() => MidJointOperations.JoinOnCircles([Square(30)], [], 0,
            [new(default, 9, 12, 10)], 1e-6))], native["join-refusals"], "unordered radii");
    }

    private static PlanarProfileLoopRecord Hole(Coordinate2 center, double radius) =>
        new([new ProfileArcRecord(center, radius, Math.Tau, -Math.Tau)]);

    private static PlanarProfileRegionRecord Disk(Coordinate2 center, double radius, params PlanarProfileLoopRecord[] holes) =>
        new(new([new ProfileArcRecord(center, radius, 0, Math.Tau)]), [.. holes]);

    private static PlanarProfileRegionRecord Square(double half, params PlanarProfileLoopRecord[] holes)
    {
        Coordinate2[] corners = [new(-half, -half), new(half, -half), new(half, half), new(-half, half)];
        return new(new([.. corners.Select((point, i) => new ProfileLineRecord(point, corners[(i + 1) % corners.Length]))]), [.. holes]);
    }

    private static EdgeRecord Edge(Coordinate3 x, Coordinate3 y, int uses) =>
        new(new CircleRecord(default, x, y, 1), 0, .1, null, null, false, null)
        {
            Uses = [.. Enumerable.Repeat(default(EdgeUseReferenceRecord), uses)],
        };

    private static BrepRecord Sheet(params EdgeRecord[] edges) =>
        new(BrepRecord.CurrentVersion, [], [.. edges], [], [], [], []);

    private static double[] Values(Coordinate3 point) => [point.X, point.Y, point.Z];
    private static double[] ConicValues(ProfileConicRecord c) => [c.Start.X, c.Start.Y, c.Apex.X, c.Apex.Y, c.End.X, c.End.Y, c.Weight];
    private static double Flag(bool result) => result ? 1 : 0;

    private static double Refused(Action call)
    {
        try { call(); }
        catch (ArgumentException) { return 1; }
        return 0;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("mid_joints", "TEDTOOLKIT_MID_JOINTS_REFERENCE");
}
