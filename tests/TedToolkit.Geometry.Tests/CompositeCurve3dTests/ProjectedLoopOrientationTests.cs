// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts composite_curve/p1.rs::orientation_of_square and additional projected-loop cases. See NOTICE.

namespace TedToolkit.Geometry.Tests.CompositeCurve3dTests;

internal sealed class ProjectedLoopOrientationTests
{
    /// <summary>Checks segment traversal, projection direction, refinement, cancellation of areas and sampled bounds.</summary>
    [Test]
    [Arguments("square")]
    [Arguments("reversed-square")]
    [Arguments("opposite-normal")]
    [Arguments("edge-on")]
    [Arguments("nearly-edge-on")]
    [Arguments("tilted")]
    [Arguments("bow-tie")]
    [Arguments("round-profile")]
    public async Task Should_match_pinned_projected_loop_winding(string key)
    {
        var x = new Point3d(1, 0, 0);
        var y = new Point3d(0, 1, 0);
        var xy = new Point3d(1, 1, 0);
        Point3d[] points = key == "bow-tie" ? [default, xy, y, x] : [default, x, xy, y];
        var normal = key switch
        {
            "opposite-normal" => new Vector3d(0, 0, -7),
            "edge-on" => new Vector3d(1, 0, 0),
            "nearly-edge-on" => new Vector3d(0, Math.Sqrt(1 - 4e-10), 2e-5),
            "tilted" => new Vector3d(0, -1, 1),
            _ => new Vector3d(0, 0, 1),
        };
        if (key == "tilted")
            points = Array.ConvertAll(points, point => new Point3d(8 + point.X, -3 + point.Y, 5 + point.Y));
        var segments = new CompositeCurveSegment[points.Length];
        for (var i = 0; i < points.Length; i++)
            segments[i] = new(new LineSegment3d(points[i], points[(i + 1) % points.Length]), key == "reversed-square");
        if (key == "reversed-square")
            Array.Reverse(segments);
        if (key == "round-profile")
            segments = [new(new Circle3d(Frame3d.Identity.Translate(new(3, -2, 0)), 2))];

        var curve = new CompositeCurve3d(segments, isClosed: true);
        var actual = curve.GetProjectedLoopOrientation(normal, out var bounds);
        var row = (await Reference())[key];
        await Assert.That(actual).IsEqualTo((ProjectedLoopOrientation)row[0]);
        var tolerance = key == "round-profile" ? .015 : 2e-13;
        await Assert.That(bounds.Min.X).IsEqualTo(row[1]).Within(tolerance);
        await Assert.That(bounds.Min.Y).IsEqualTo(row[2]).Within(tolerance);
        await Assert.That(bounds.Max.X).IsEqualTo(row[3]).Within(tolerance);
        await Assert.That(bounds.Max.Y).IsEqualTo(row[4]).Within(tolerance);
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("composite_curve_operations", "TEDTOOLKIT_COMPOSITE_OPERATIONS_REFERENCE");
}
