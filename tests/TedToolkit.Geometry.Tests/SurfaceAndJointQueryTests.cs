// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using Model = TedToolkit.Geometry.AnalyticSurfaceDefinition;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceAndJointQueryTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("plane-flipped")]
    [Arguments("plane-tilted-in")]
    [Arguments("plane-tilted-out")]
    [Arguments("plane-far-in")]
    [Arguments("plane-far-out")]
    [Arguments("plane-translated-in")]
    [Arguments("plane-translated-out")]
    [Arguments("plane-exact-zero-tol")]
    [Arguments("plane-small-direction")]
    [Arguments("plane-large-direction")]
    [Arguments("cylinder-flipped")]
    [Arguments("cylinder-axis-in")]
    [Arguments("cylinder-axis-out")]
    [Arguments("cylinder-radius-in")]
    [Arguments("cylinder-radius-out")]
    [Arguments("cylinder-far-in")]
    [Arguments("cylinder-far-out")]
    [Arguments("cylinder-moved")]
    [Arguments("cylinder-huge-axis")]
    [Arguments("cone-opposite-nappe")]
    [Arguments("cone-angle-in")]
    [Arguments("cone-angle-out")]
    [Arguments("cone-apex-out")]
    [Arguments("cone-cylinder-out")]
    [Arguments("cone-cylinder-zero")]
    [Arguments("sphere-center-in")]
    [Arguments("sphere-center-out")]
    [Arguments("sphere-radius-out")]
    [Arguments("torus-flipped")]
    [Arguments("torus-center-out")]
    [Arguments("torus-major-out")]
    [Arguments("torus-minor-out")]
    [Arguments("torus-far-in")]
    [Arguments("torus-far-out")]
    [Arguments("torus-as-sphere")]
    [Arguments("torus-sphere-out")]
    [Arguments("mixed-plane-sphere")]
    public async Task Should_compare_untrimmed_analytic_supports_symmetrically(string key)
    {
        var (first, second, tolerance, center, half) = SurfaceCase(key);
        var box = Cube(center, half);
        var observation = await Native(key);
        var forward = SurfaceOperations.AreSameSurface(first, second, box, tolerance);
        var reverse = SurfaceOperations.AreSameSurface(second, first, box, tolerance);
        await Assert.That(forward).IsEqualTo(observation[0] == 1).Because(key);
        await Assert.That(reverse).IsEqualTo(observation[1] == 1).Because(key);
        await Assert.That(reverse).IsEqualTo(forward);
    }

    [Test]
    [Arguments("invalid-surface-direction")]
    [Arguments("invalid-surface-center")]
    [Arguments("invalid-surface-angle")]
    [Arguments("invalid-surface-radius")]
    [Arguments("invalid-surface-box")]
    [Arguments("invalid-surface-tolerance")]
    public async Task Should_validate_parameters_before_equal_definition_shortcut(string key)
    {
        var (first, second, tolerance, center, half) = SurfaceCase(key);
        var observation = await Native(key);
        await Assert.That(observation[0]).IsEqualTo(-1);
        await Assert.That(observation[1]).IsEqualTo(-1);
        if (key is "invalid-surface-box" or "invalid-surface-tolerance")
            await Assert.That(() => SurfaceOperations.AreSameSurface(first, second, Cube(center, half), tolerance))
                .Throws<ArgumentOutOfRangeException>();
        else
            await Assert.That(() => SurfaceOperations.AreSameSurface(first, second, Cube(center, half), tolerance))
                .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("flush-box")]
    [Arguments("flush-overlap")]
    [Arguments("flush-near")]
    [Arguments("flush-gap")]
    [Arguments("flush-tangential")]
    [Arguments("flush-small-face")]
    [Arguments("flush-big-body")]
    [Arguments("flush-cylinder")]
    public async Task Should_match_back_to_back_planar_centroids_through_records(string key)
    {
        var target = Box(default, 10, 10, 10);
        var tool = key switch
        {
            "flush-box" => Box(new(0, 10, 0), 10, 10, 10),
            "flush-overlap" => Box(new(5, 0, 0), 10, 10, 10),
            "flush-near" => Box(new(0, 10.001, 0), 10, 10, 10),
            "flush-gap" => Box(new(0, 10.003, 0), 10, 10, 10),
            "flush-tangential" => Box(new(30, 10, 0), 10, 10, 10),
            "flush-small-face" => Box(new(3, 10, 3), .005, 1, .005),
            "flush-big-body" => Box(new(0, 10, 0), 1e7, 10, 10),
            "flush-cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(5, 5, 10)), 3, 4),
            _ => throw new ArgumentException("Unrecognized flush fixture.", nameof(key)),
        };
        var points = BrepOperations.FindFlushContactPoints(BrepConverter.ToRecord(target), BrepConverter.ToRecord(tool));
        // The d8b62e4 capture records the historical plane-only behavior for this case.
        // Current SolidCore issue_33609 requires actual trimmed overlap and returns no points.
        if (key == "flush-tangential")
            await Assert.That(points.Length).IsEqualTo(0);
        else
            await Values(key, points.SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray(), 1e-8);
        await Assert.That(BrepOperations.FindFlushContactPoints(BrepConverter.ToRecord(target), BrepConverter.ToRecord(target)).Length)
            .IsEqualTo(0);
    }

    [Test]
    public async Task Should_recover_uv_trims_for_flush_centroids_without_changing_the_tool()
    {
        var target = Box(default, 10, 10, 10);
        var tool = Box(new(0, 10, 0), 10, 10, 10);
        var loops = new BrepLoop[tool.Loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            var edges = tool.Loops[i].Edges.ToArray();
            for (var j = 0; j < edges.Length; j++)
                edges[j] = edges[j] with { ParameterCurve = null! };
            loops[i] = new(edges);
        }
        var missing = new Brep(tool.Vertices.ToArray(), tool.Edges.ToArray(), loops, tool.Faces.ToArray(), tool.Shells.ToArray(),
            tool.Regions.ToArray(), tool.Tolerance);
        await Values("flush-box", target.FindFlushContactPoints(missing).SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray());
        await Assert.That(missing.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    [Test]
    public async Task Should_limit_flush_contacts_and_use_strict_plane_offset()
    {
        var baseBody = Box(default, 40, 10, 2);
        var tool = Box(new(1, 2, 2), 1, 1, 2);
        for (var i = 1; i < 10; i++)
            tool = Brep.Boolean(tool, Box(new(1 + 3 * i, 2, 2), 1, 1, 2), BrepBooleanOperation.Union);
        var points = baseBody.FindFlushContactPoints(tool);
        await Values("flush-limit", [points.Length]);
        await Assert.That(points.Select(point => point.X).Distinct().Count()).IsEqualTo(points.Length);
        foreach (var point in points)
        {
            await Assert.That(point.Y).IsEqualTo(2.5).Within(1e-10);
            await Assert.That(point.Z).IsEqualTo(2).Within(1e-10);
        }
        var opposite = new Vector3d(0, -1, 0);
        await Assert.That(Brep.AreFacePlanesInFlushContact(opposite, new(5, 10, 5), Y, new(5, 10, 5), .001)).IsTrue();
        await Assert.That(Brep.AreFacePlanesInFlushContact(Y, new(5, 10, 5), Y, new(5, 10, 5), .001)).IsFalse();
        await Assert.That(Brep.AreFacePlanesInFlushContact(opposite, new(5, .125, 5), Y, default, .125)).IsFalse();
    }

    [Test]
    [Arguments("axes-top", 0, 0, 1)]
    [Arguments("axes-bottom", 0, 0, -3)]
    [Arguments("axes-x", 1, 0, 0)]
    [Arguments("axes-y", 0, -1, 0)]
    [Arguments("axes-tilted", .3, -.4, .8)]
    [Arguments("axes-z-tie", 1, 1, 1)]
    [Arguments("axes-x-tie", 1, 1, 0)]
    [Arguments("axes-overflow", 1e200, 0, 0)]
    [Arguments("invalid-axes-short", 1e-13, 0, 0)]
    [Arguments("invalid-axes-zero", 0, 0, 0)]
    [Arguments("invalid-axes-nan", double.NaN, 0, 1)]
    public async Task Should_match_projected_joint_offset_axes(string key, double x, double y, double z)
    {
        var normal = new Vector3d(x, y, z);
        var observation = await Native(key);
        if (observation.Length == 1)
        {
            await Assert.That(observation[0]).IsEqualTo(-1);
            await Assert.That(() => JointOffsetOperations.GetAxes(normal)).Throws<ArgumentException>();
            return;
        }
        var (u, v) = JointOffsetOperations.GetAxes(normal);
        await Values(key, [u.X, u.Y, u.Z, v.X, v.Y, v.Z]);
        await Assert.That(u.Length).IsEqualTo(1).Within(1e-12);
        await Assert.That(v.Length).IsEqualTo(1).Within(1e-12);
        if (key != "axes-overflow")
        {
            await Assert.That(u.Dot(normal)).IsEqualTo(0).Within(1e-12);
            await Assert.That(v.Dot(normal)).IsEqualTo(0).Within(1e-12);
        }
    }

    [Test]
    [Arguments("map-first")]
    [Arguments("map-second")]
    [Arguments("map-turned")]
    [Arguments("map-skew")]
    [Arguments("invalid-map-sense")]
    [Arguments("invalid-map-axis")]
    [Arguments("invalid-map-normal")]
    public async Task Should_match_attachment_frame_offset_maps(string key)
    {
        var h = Math.Sqrt(.5);
        var up = new Transform3d(new(5, 6, 7), Y, new(-1, 0, 0), Z);
        var skew = new Transform3d(default, new(1, 2, 1), new(2, -1, 0), new(.3, -.4, .8));
        (Transform3d frame, double sign) = key switch
        {
            "map-first" => (up, 1),
            "map-second" => (up, -1),
            "map-turned" => (new(default, new(h, h, 0), new(-h, h, 0), Z), 1),
            "map-skew" => (skew, 2),
            "invalid-map-sense" => (skew, double.PositiveInfinity),
            "invalid-map-axis" => (new(default, new(double.PositiveInfinity, 0, 0), Y, Z), 1),
            "invalid-map-normal" => (new(default, X, Y, default(Vector3d)), 1),
            _ => throw new ArgumentException("Unrecognized map fixture.", nameof(key)),
        };
        var observation = await Native(key);
        if (observation.Length == 1)
        {
            await Assert.That(observation[0]).IsEqualTo(-1);
            await Assert.That(() => JointOffsetOperations.GetMap(frame, sign)).Throws<ArgumentException>();
            return;
        }
        var map = JointOffsetOperations.GetMap(frame, sign);
        await Values(key, [map.FrameX.X, map.FrameX.Y, map.FrameY.X, map.FrameY.Y]);
        var offset = new Vector2d(7, -3);
        var (u, v) = JointOffsetOperations.GetAxes(frame.ZAxis);
        var world = u.Scale(offset.X).Add(v.Scale(offset.Y));
        var result = map.Transform(offset);
        await Assert.That(result.X).IsEqualTo(-sign * frame.XAxis.Dot(world)).Within(1e-11);
        await Assert.That(result.Y).IsEqualTo(-sign * frame.YAxis.Dot(world)).Within(1e-11);
    }

    private static (Model First, Model Second, double Tolerance, Point3d Center, double Half) SurfaceCase(string key)
    {
        Model flat = new Model.Plane(default, Z);
        Model tilt = new Model.Plane(default, new(0, 1e-8, 1));
        Model farTilt = new Model.Plane(default, new(-5e-8, 0, 1));
        Model tube = new Model.Cylinder(new(1, 2, 0), Z, 3);
        Model lean = new Model.Cylinder(default, new(5e-8, 0, 1), 3);
        Model cone = new Model.Cone(default, Z, .5);
        Model wider = new Model.Cone(default, Z, Math.Atan(Math.Tan(.5) + 1e-7));
        Model ball = new Model.Sphere(default, 1);
        Model ring = new Model.Torus(default, Y, 5, 1);
        Model bigRing = new Model.Torus(default, Z, 1000, 2);
        Model bigTilt = new Model.Torus(default, new(5e-8, 0, 1), 1000, 2);
        var far = new Point3d(1e6, 1e6, 1e6);
        Model translated = new Model.Plane(far, new(1, 2, 2));
        Model moved = new Model.Plane(new(1e6 + 1e-7, 1e6 + 2e-7, 1e6 + 2e-7), new(4, 8, 8));
        return key switch
        {
            "plane-flipped" => (flat, new Model.Plane(new(5, -3, 0), new(0, 0, -2)), 1e-9, default, 50),
            "plane-tilted-in" => (flat, tilt, 5.1e-7, default, 50),
            "plane-tilted-out" => (flat, tilt, 4.9e-7, default, 50),
            "plane-far-in" => (flat, farTilt, 5.1e-5, new(1000, 0, 0), 5),
            "plane-far-out" => (flat, farTilt, 1e-6, new(1000, 0, 0), 5),
            "plane-translated-in" => (translated, moved, 1e-6, far, 10),
            "plane-translated-out" => (translated, moved, 1e-7, far, 10),
            "plane-exact-zero-tol" => (translated, translated, 0, new(1e9, -1e9, 1e9), 5),
            "plane-small-direction" => (new Model.Plane(default, new(1e-200, 0, 0)), new Model.Plane(default, X), 1e-9, default, 20),
            "plane-large-direction" => (new Model.Plane(default, new(1e200, 0, 0)), new Model.Plane(default, X), 1e-9, default, 20),
            "cylinder-flipped" => (tube, new Model.Cylinder(new(1, 2, -40), new(0, 0, -5), 3), 1e-9, default, 25),
            "cylinder-axis-in" => (tube, new Model.Cylinder(new(1 + 2e-6, 2, 0), Z, 3), 3e-6, default, 25),
            "cylinder-axis-out" => (tube, new Model.Cylinder(new(1 + 2e-6, 2, 0), Z, 3), 1e-6, default, 25),
            "cylinder-radius-in" => (tube, new Model.Cylinder(new(1, 2, 0), Z, 3 + 2e-6), 3e-6, default, 25),
            "cylinder-radius-out" => (tube, new Model.Cylinder(new(1, 2, 0), Z, 3 + 2e-6), 1e-6, default, 25),
            "cylinder-far-in" => (new Model.Cylinder(default, Z, 3), lean, 6e-5, new(0, 0, 1000), 5),
            "cylinder-far-out" => (new Model.Cylinder(default, Z, 3), lean, 1e-6, new(0, 0, 1000), 5),
            "cylinder-moved" => (new Model.Cylinder(default, new(1e-8, 0, 1), 5),
                new Model.Cylinder(new(1e-5, 0, 1000), new(1e-8, 0, 1), 5), 1e-9, default, 5),
            "cylinder-huge-axis" => (new Model.Cylinder(default, new(1e200, 0, 0), 3),
                new Model.Cylinder(default, new(-1, 0, 0), 3), 1e-9, default, 5),
            "cone-opposite-nappe" => (cone, new Model.Cone(default, new(0, 0, -1), .5), 1e-9, default, 10),
            "cone-angle-in" => (cone, wider, 1.01e-6, default, 10),
            "cone-angle-out" => (cone, wider, .99e-6, default, 10),
            "cone-apex-out" => (cone, new Model.Cone(new(0, 0, 1e-5), Z, .5), 1e-6, default, 10),
            "cone-cylinder-out" => (cone, new Model.Cylinder(default, Z, 1), 1e-3, default, 10),
            "cone-cylinder-zero" => (new Model.Cone(default, Z, 0), new Model.Cylinder(default, Z, 0), 0, default, 10),
            "sphere-center-in" => (ball, new Model.Sphere(new(1e-6, 0, 0), 1), 2e-6, default, 10),
            "sphere-center-out" => (ball, new Model.Sphere(new(1e-6, 0, 0), 1), 1e-7, default, 10),
            "sphere-radius-out" => (ball, new Model.Sphere(default, 1 + 1e-6), 1e-7, default, 10),
            "torus-flipped" => (ring, new Model.Torus(default, new(0, -1, 0), 5, 1), 1e-9, default, 10),
            "torus-center-out" => (ring, new Model.Torus(new(0, 0, 1e-5), Y, 5, 1), 1e-6, default, 10),
            "torus-major-out" => (ring, new Model.Torus(default, Y, 5 + 1e-5, 1), 1e-6, default, 10),
            "torus-minor-out" => (ring, new Model.Torus(default, Y, 5, 1 + 1e-5), 1e-6, default, 10),
            "torus-far-in" => (bigRing, bigTilt, 6e-5, new(1000, 0, 0), 5),
            "torus-far-out" => (bigRing, bigTilt, 1e-6, new(1000, 0, 0), 5),
            "torus-as-sphere" => (new Model.Torus(default, Z, 0, 1), ball, 1e-9, default, 10),
            "torus-sphere-out" => (ring, ball, 1e-3, default, 10),
            "mixed-plane-sphere" => (flat, ball, 1, default, 1),
            "invalid-surface-direction" => (flat, new Model.Plane(default, default), 1, default, 1),
            "invalid-surface-center" => (new Model.Sphere(new(double.NaN, 0, 0), 1), ball, 1, default, 1),
            "invalid-surface-angle" => (new Model.Cone(default, Z, Math.PI / 2), cone, 1, default, 1),
            "invalid-surface-radius" => (new Model.Cylinder(default, Z, double.PositiveInfinity), tube, 1, default, 1),
            "invalid-surface-box" => (flat, flat, 1, default, 0),
            "invalid-surface-tolerance" => (flat, flat, -1, default, 1),
            _ => throw new ArgumentException("Unrecognized surface fixture.", nameof(key)),
        };
    }

    private static Bounds3d Cube(Point3d midpoint, double half) =>
        new(new(midpoint.X - half, midpoint.Y - half, midpoint.Z - half), new(midpoint.X + half, midpoint.Y + half, midpoint.Z + half));

    private static Brep Box(Point3d origin, double width, double depth, double height) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), width, depth, height);

    private static async Task Values(string key, double[] values, double tolerance = 1e-12)
    {
        var expected = await Native(key);
        await Assert.That(values.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key}, value {i}");
    }

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("surface_and_joint_queries", "TEDTOOLKIT_SURFACE_AND_JOINT_QUERIES_REFERENCE"))[key];
}
