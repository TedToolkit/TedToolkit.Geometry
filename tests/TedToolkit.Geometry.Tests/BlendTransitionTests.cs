// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendTransitionTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private const double Tolerance = 1e-9;

    [Test]
    [Arguments("wedge-chamfer")]
    [Arguments("wedge-inward")]
    [Arguments("wedge-convex")]
    [Arguments("wedge-concave")]
    [Arguments("wedge-reversed")]
    [Arguments("wedge-skew")]
    [Arguments("wedge-coincident")]
    [Arguments("wedge-zero")]
    [Arguments("wedge-duplicate")]
    [Arguments("wedge-one-face")]
    [Arguments("wedge-plane-through-middle")]
    [Arguments("wedge-no-wall")]
    [Arguments("wedge-tilted-cylinder")]
    [Arguments("wedge-undefined")]
    [Arguments("wedge-bad-tolerance")]
    public async Task Should_match_gap_wedge_sides_witnesses_and_refusals(string key)
    {
        var first = new LineSegment3d(new(0, 0, 9), new(10, 0, 9));
        var second = new LineSegment3d(new(0, 1, 10), new(10, 1, 10));
        GapWallPlane[] planes = [new(new(0), new(0, -1, 0), 0), new(new(1), Z, 10), new(new(2), new(-1, 0, 0), 0), new(new(3), X, 10)];
        var half = Math.Sqrt(.5);
        GapFaceDefinition face = key switch
        {
            "wedge-inward" => new GapFaceDefinition.Plane(new(0, half, -half)),
            "wedge-convex" or "wedge-reversed" => new GapFaceDefinition.Cylinder(new(new(0, 1, 9), X, 1), true),
            "wedge-concave" => new GapFaceDefinition.Cylinder(new(new(0, 1, 9), X, 1), false),
            "wedge-tilted-cylinder" => new GapFaceDefinition.Cylinder(new(new(0, 1, 9), Y, 1), true),
            "wedge-undefined" => new GapFaceDefinition.Plane(X),
            _ => new GapFaceDefinition.Plane(new(0, -half, half)),
        };
        switch (key)
        {
            case "wedge-reversed": second = new(second.End, second.Start); break;
            case "wedge-skew": second = new(second.Start, new(10, 2, 10)); break;
            case "wedge-coincident": second = first; break;
            case "wedge-zero": first = new(first.Start, first.Start); break;
            case "wedge-duplicate": planes = [.. planes, planes[0] with { Face = new(4) }]; break;
            case "wedge-one-face": planes[1] = planes[1] with { Face = planes[0].Face }; break;
            case "wedge-plane-through-middle": planes = [.. planes, new(new(5), X, 5)]; break;
            case "wedge-no-wall": planes = planes[1..]; break;
        }

        var tolerance = key == "wedge-bad-tolerance" ? double.NaN : Tolerance;
        if (!BlendTransitionOperations.TryCreateGapWedge(first, second, face, planes, tolerance, out var wedge))
        {
            await Compare(key, [0]);
            return;
        }

        var middle = wedge.FaceMiddle;
        List<double> actual = [1, Flag(wedge.ShouldAdd), middle.X, middle.Y, middle.Z, Flag(wedge.OppositeSegmentPoint.HasValue)];
        if (wedge.OppositeSegmentPoint is { } segment)
            actual.AddRange([segment.X, segment.Y, segment.Z]);
        foreach (var side in wedge.Sides)
            actual.AddRange([side.Normal.X, side.Normal.Y, side.Normal.Z, side.Offset, side.Face?.Index ?? -1]);
        await Compare(key, actual);

        var corner = new Point3d(5, 0, 10);
        foreach (var side in wedge.Sides)
            await Assert.That(SignedDistance(side, corner)).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(SignedDistance(wedge.Sides[^1], new(5, 1, 9))).IsGreaterThan(0);
        if (face is GapFaceDefinition.Cylinder cylinder)
        {
            var radial = middle.OffsetFrom(cylinder.Support.Origin).Cross(cylinder.Support.Axis);
            await Assert.That(radial.Length).IsEqualTo(cylinder.Support.Radius).Within(Tolerance);
        }
    }

    [Test]
    [Arguments("trough-facing")]
    [Arguments("trough-opposite")]
    [Arguments("trough-reverse-axis")]
    [Arguments("trough-tilt")]
    [Arguments("trough-axial")]
    [Arguments("trough-edge")]
    [Arguments("trough-axis-pick")]
    [Arguments("trough-zero-axis")]
    [Arguments("trough-zero-radius")]
    [Arguments("trough-invalid-box")]
    public async Task Should_match_the_selected_trough_half_and_tangent_wings(string key)
    {
        Point3d origin = new(30, 20, 0);
        var diagonal = 10 * Math.Sqrt(.5);
        Point3d near = new(30 + diagonal, 20 + diagonal, 0);
        Point3d high = new(60, 28, 4);
        Vector3d axis = new(0, 0, 2);
        Vector3d travel = new(3, 0, 0);
        var radius = 10d;
        switch (key)
        {
            case "trough-opposite": travel = new(-1, 0, 0); break;
            case "trough-reverse-axis": axis = new(0, 0, -3); travel = new(3, 0, -5); break;
            case "trough-tilt": axis = new(0, 3, 4); radius = 7; near = new(35, 22.4, -1.8); travel = new(2, 1.5, 2); break;
            case "trough-axial": travel = Z; break;
            case "trough-edge": near = new(30, 30, 0); travel = X; break;
            case "trough-axis-pick": near = origin; travel = X; break;
            case "trough-zero-axis": axis = default; travel = X; break;
            case "trough-zero-radius": radius = 0; travel = X; break;
            case "trough-invalid-box": high = new(double.PositiveInfinity, 0, 0); travel = X; break;
        }
        var bounds = new Bounds3d(new(-10, 22, 0), high);
        if (!BlendTransitionOperations.TryCreateFacingTrough(new(origin, axis, radius), near, travel, bounds, out var section))
        {
            await Compare(key, [0]);
            return;
        }

        var frame = section.Frame;
        var x = frame.XAxis;
        var y = frame.YAxis;
        await Compare(key, [1, frame.Origin.X, frame.Origin.Y, frame.Origin.Z, x.X, x.Y, x.Z, y.X, y.Y, y.Z,
            section.Radius, FacingTroughSection.StartAngleRadians, section.SweepRadians, section.Reach,
            section.TopWing.X, section.TopWing.Y, section.Top.X, section.Top.Y, section.Bottom.X, section.Bottom.Y,
            section.BottomWing.X, section.BottomWing.Y]);

        var segments = section.GetSegments();
        await Assert.That(segments[0] is ProfileLine && segments[1] is ProfileArc && segments[2] is ProfileLine).IsTrue();
        var arc = (ProfileArc)segments[1];
        await Assert.That(arc.Start.OffsetFrom(segments[0].End).Length).IsLessThan(Tolerance);
        await Assert.That(arc.End.OffsetFrom(segments[2].Start).Length).IsLessThan(Tolerance);
        await Assert.That(arc.Start.OffsetFrom(arc.Center).Dot(segments[0].End.OffsetFrom(segments[0].Start))).IsEqualTo(0).Within(Tolerance);
        await Assert.That(arc.End.OffsetFrom(arc.Center).Dot(segments[2].End.OffsetFrom(segments[2].Start))).IsEqualTo(0).Within(Tolerance);
        await Assert.That(frame.ZAxis.Dot(axis)).IsEqualTo(axis.Length).Within(Tolerance);
    }

    [Test]
    [Arguments("keep-square", 1, 0, 1)]
    [Arguments("keep-lean", 1.6, .6, .8)]
    [Arguments("keep-obstructed", 4.5, .6, .8)]
    [Arguments("keep-diameter", 4, 0, 1)]
    [Arguments("keep-too-high", 5, 0, 1)]
    [Arguments("keep-height-zero", 0, 0, 1)]
    [Arguments("keep-invalid", double.NaN, .6, .8)]
    public async Task Should_match_the_keep_edge_section_and_wall_clearance(string key, double length, double x, double y)
    {
        const double radius = 2;
        var wall = new KeepEdgeWallFrame(x, y);
        if (BlendTransitionOperations.GetKeepEdgeSection(length, wall, radius) is not { } section)
        {
            await Compare(key, [0]);
            return;
        }

        await Compare(key, [1, section.Height, section.TopStation, section.Run, section.CenterStation,
            section.SweepRadians, Flag(KeepEdgeRoundQueries.ClearsWall(section, wall, radius, Tolerance))]);
        var arc = section.ToArc(radius);
        await Assert.That(arc.Start.Y).IsEqualTo(0).Within(Tolerance);
        await Assert.That(arc.End.X).IsEqualTo(section.TopStation).Within(Tolerance);
        await Assert.That(arc.End.Y).IsEqualTo(section.Height).Within(Tolerance);
    }

    [Test]
    public async Task Should_match_wall_frames_top_stations_prism_margins_and_end_classifications()
    {
        Vector3d lean = new(.6, 0, .8);
        foreach (var (key, intoWall, wallNormal) in new (string, Vector3d, Vector3d)[]
        {
            ("wall-square", Z, X), ("wall-lean", lean, X), ("wall-down", new(0, 0, -1), X), ("wall-convex", Z, new(-1, 0, 0)),
        })
        {
            var wall = KeepEdgeRoundQueries.GetWallFrame(X, intoWall, Z, wallNormal);
            await Compare(key, wall is { } frame ? [1, frame.FloorComponent, frame.RiseComponent,
                KeepEdgeRoundQueries.GetWallHeight(default, new(.9, 2, 1.2), intoWall, frame)] : [0]);
        }
        foreach (var (key, end) in new (string, Point3d)[]
        {
            ("top-parallel", new(1.2, 8, 1.6)), ("top-lean", new(1.8, 8, 2.4)), ("top-point", new(1.2, 0, 1.6)),
        })
        {
            var top = KeepEdgeRoundQueries.GetTopEdge(default, new(new(1.2, 0, 1.6), end), lean, Y);
            await Compare(key, top is { } edge ? [1, edge.FirstStation, edge.LastStation, Flag(edge.IsParallel)] : [0]);
        }
        var forward = KeepEdgeRoundQueries.GetPrismSpan(new(default, new(0, 10, 0)), X, Z, Y, 2, 3);
        var backward = KeepEdgeRoundQueries.GetPrismSpan(new(new(0, 10, 0), default), X, Z, new(0, -1, 0), 2, 3);
        await Compare("prism-forward", [forward.Min, forward.Max]);
        await Compare("prism-backward", [backward.Min, backward.Max]);
        await Compare("ends", [(int)KeepEdgeRoundQueries.ClassifyPlaneEnd(Y, Z, Y), (int)KeepEdgeRoundQueries.ClassifyPlaneEnd(X, Z, Y),
            (int)KeepEdgeRoundQueries.ClassifyPlaneEnd(new(0, .6, .8), Z, Y), Flag(KeepEdgeRoundQueries.IsCylinderEndUpright(X, Y, Z)),
            Flag(KeepEdgeRoundQueries.IsCylinderEndUpright(X, Z, Z))]);
        var direction = KeepEdgeRoundQueries.GetUnitBetween(new(1, 2, 3), new(1, 5, 7))!.Value;
        await Compare("unit-between", [direction.X, direction.Y, direction.Z]);
        await Compare("unit-coincident", [Flag(KeepEdgeRoundQueries.GetUnitBetween(default, default) is null)]);
    }

    private static double SignedDistance(GapWedgeSide side, Point3d point) => point.GetSignedProjection(default, side.Normal) - side.Offset;

    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task Compare(string key, IReadOnlyList<double> actual)
    {
        var reference = await SolidCoreReference.ReadObservations("blend_transitions", "TEDTOOLKIT_BLEND_TRANSITIONS_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Count).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(Tolerance).Because($"{key}, value {i}");
    }
}
