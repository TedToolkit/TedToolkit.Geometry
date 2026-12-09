// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class LinearSweepCylinderTests
{
    private const double Radius = .4;

    /// <summary>Checks the full circular wall and the near-circle control from SolidCore #1507.</summary>
    [Test]
    [Arguments(0d, true)]
    [Arguments(5e-7, false)]
    [Arguments(.25, false)]
    public async Task Should_use_a_cylindrical_chart_only_for_the_certified_complete_circle(double stretch, bool circular)
    {
        var body = BrepPrimitives.CreateLinearSweep([Profile(stretch)], new(0, 0, 1), 1);
        var wall = body.Faces.ToArray().Single(face => !face.NurbsForm.Weights.IsEmpty);
        var radius = (wall.SurfaceLabel as CylinderFaceLabel)?.Radius;

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(radius.HasValue).IsEqualTo(circular);
        if (circular)
            await Assert.That(radius!.Value).IsEqualTo(Radius).Within(1e-12);
        else
            await Assert.That(wall.SurfaceLabel).IsNull();

        await Assert.That(wall.NurbsForm.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(wall.NurbsForm.DomainV.Start).IsEqualTo(0);
        await Assert.That(wall.NurbsForm.DomainV.End).IsEqualTo(circular ? Math.Tau * Radius : 1).Within(1e-12);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(Math.PI * Radius * Radius * (1 + stretch)).Within(1e-9);
    }

    /// <summary>Checks the starting center, seam radial, and signed axis of a placed cylinder.</summary>
    [Test]
    [Arguments(2.25)]
    [Arguments(-2.25)]
    public async Task Should_place_the_cylinder_label_at_the_near_cap_along_the_signed_sweep(double distance)
    {
        var source = Profile(0);
        var points = Array.ConvertAll(source.ControlPoints.ToArray(), point => new Point3d(2, 3 + (point.Y - .5), -4 + (point.X - .5)));
        var placed = new BSplineCurve(source.Degree, points, source.Knots, source.Weights);
        var body = BrepPrimitives.CreateLinearSweep([placed], new(7, 0, 0), distance);
        var wall = body.Faces.ToArray().Single(face => !face.NurbsForm.Weights.IsEmpty);
        var label = (CylinderFaceLabel)wall.SurfaceLabel!;
        var frame = label.Frame;

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(frame.Origin.TryGetDistance(new(2, 3, -4), out var centerError)).IsTrue();
        await Assert.That(centerError.Value).IsLessThan(1e-12);
        await Assert.That(frame.ZAxis.Dot(new(Math.Sign(distance), 0, 0))).IsEqualTo(1).Within(1e-12);
        await Assert.That(frame.XAxis.Dot(new(0, 0, 1))).IsEqualTo(1).Within(1e-12);
        await Assert.That(frame.EvaluatePlane(new(label.Radius, 0)).TryGetDistance(points[0], out var seamError)).IsTrue();
        await Assert.That(seamError.Value).IsLessThan(1e-12);
        await Assert.That(wall.NurbsForm.DomainU).IsEqualTo((0d, Math.Abs(distance)));
        await Assert.That(wall.NurbsForm.DomainV.End).IsEqualTo(Math.Tau * Radius).Within(1e-12);
    }

    /// <summary>Checks the generic chart when a circular profile is translated obliquely.</summary>
    [Test]
    public async Task Should_keep_an_oblique_circular_sheet_on_the_generic_chart()
    {
        var body = BrepPrimitives.CreateLinearSweep([Profile(0)], new(1, 0, 7), 2.25, capEnds: false);
        var wall = body.Faces.ToArray().Single();

        await Assert.That(wall.SurfaceLabel).IsNull();
        await Assert.That(wall.NurbsForm.DomainU).IsEqualTo((0d, 2.25));
        await Assert.That(wall.NurbsForm.DomainV).IsEqualTo((0d, 1d));
    }

    /// <summary>Checks the original wall charts at both stations of a repeated translation.</summary>
    [Test]
    public async Task Should_keep_the_wall_charts_of_a_repeated_linear_sweep()
    {
        var body = BrepPrimitives.CreateLinearSweep([Profile(0)], new(0, 0, 1), 1, repetitions: 2, capEnds: false);

        await Assert.That(body.Faces.Length).IsEqualTo(2);
        foreach (var wall in body.Faces.ToArray())
        {
            await Assert.That(wall.SurfaceLabel).IsNull();
            await Assert.That(wall.NurbsForm.DomainU).IsEqualTo((0d, 1d));
            await Assert.That(wall.NurbsForm.DomainV).IsEqualTo((0d, 1d));
        }
    }

    private static BSplineCurve Profile(double stretch)
    {
        // The authored rational control net in issue_1507_linear_sweep_arc_zero.rs.
        var r = Radius;
        (double X, double Y)[] pairs =
        [
            (r, 0), (r, r), (0, r), (-r, r), (-r, 0), (-r, -r), (0, -r), (r, -r), (r, 0),
        ];
        var points = Array.ConvertAll(pairs, pair => new Point3d(.5 + pair.X * (1 + stretch), .5 + pair.Y, -1));
        var weight = Math.Sqrt(.5);
        return new(2, points, [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1],
            [1, weight, 1, weight, 1, weight, 1, weight, 1]);
    }
}
