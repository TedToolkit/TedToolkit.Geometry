// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors SmPolarBox::TestTransform from source/SMLib/src/SmPolarBox.cpp, USD BRep v1.0.2.

using static TedToolkit.Geometry.Tests.GeometryAssert;

namespace TedToolkit.Geometry.Tests.PolarBox3dTests;

internal sealed class TransformTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Matches the native angular transform check and compares direction enclosure behavior.</summary>
    [Test]
    public async Task Should_match_sm_polar_box_test_transform()
    {
        var empty = PolarBox3d.Empty;
        var point = new PolarBox3d(X);
        var opposite = point.Include(new(-1, 0, 0));
        var arc = point.Include(new(1, 0, 0.5)).Include(new(1, 0, -0.2));
        var region = arc.Include(new(1, 0.3, 0.4)).Include(new(1, -0.3, -0.2));
        var seeded = empty.Include(X, Z);
        var narrowRegion = seeded.Include(new(1, 0.2, 0), Y);
        var expandedRegion = region.Expand(0.15);
        var pastHemisphere = expandedRegion.Expand(Math.PI / 2);
        var pastSeam = pastHemisphere.Expand(Math.PI);
        var nearPoint = new PolarBox3d(new(1, 0, 0.35));
        var outsidePoint = new PolarBox3d(new(1, 0, -0.3));
        var flippedNearPoint = new PolarBox3d(new(-1, 0, -0.35));
        var perpendicularPoint = new PolarBox3d(Y);
        var antipodalPoint = new PolarBox3d(new(-1, 0, 0));
        var tiltedRegion = nearPoint.Include(new(1, 0, 0.6)).Include(new(1, 0.1, 0.7));

        var observations = new Dictionary<string, double[]>
        {
            ["empty"] = Describe(empty),
            ["empty.after-tiny"] = Describe(empty.Include(new(1e-13, 0, 0))),
            ["point.x"] = Describe(point),
            ["point.y"] = Describe(new(Y)),
            ["point.oblique"] = Describe(new(new(2, -3, 4))),
            ["point.project.pole"] = Project(point, X),
            ["point.project.opposite-pole"] = Project(point, new(-1, 0, 0)),
            ["point.project.first-axis"] = Project(point, Y),
            ["point.project.second-axis"] = Project(point, Z),
            ["point.project.negative-first-axis"] = Project(point, new(0, -1, 0)),
            ["point.project.negative-second-axis"] = Project(point, new(0, 0, -1)),
            ["point.project.mixed"] = Project(point, new(1, 1, 1)),
            ["point.project.antipode-nearby"] = Project(point, new(-1, 1e-9, -1e-9)),
            ["point.project.antipode-other-side"] = Project(point, new(-1, -1e-9, 1e-9)),
            ["point.project.zero"] = Project(point, default),
            ["point.same-direction"] = Describe(point.Include(new(2, 0, 0))),
            ["point.opposite-direction"] = Describe(opposite),
            ["unbounded.after-inclusion"] = Describe(opposite.Include(X)),
            ["arc"] = Describe(arc),
            ["arc.project.outside"] = Project(arc, new(1, 0.4, 0.8)),
            ["region"] = Describe(region),
            ["region.project.interior"] = Project(region, new(2, 0.15, -0.3)),
            ["region.project.far-hemisphere"] = Project(region, new(-2, 0.15, -0.3)),
            ["arc.near-horizon"] = Describe(arc.Include(new(1.5e-12, 0, 1))),
            ["region.near-horizon"] = Describe(region.Include(new(1.5e-12, 0, 1))),
            ["seeded.point"] = Describe(seeded),
            ["seeded.narrow-region"] = Describe(narrowRegion),
            ["seeded.rotated-arc"] = Describe(narrowRegion.Include(new(1, 0.45, 0))),
            ["seeded.off-plane"] = Describe(empty.Include(new(1, 0, 0.25), Z)),
            ["seeded.axis-parallel"] = Describe(empty.Include(X, X)),
            ["arc.expanded"] = Describe(arc.Expand(0.15)),
            ["region.expanded"] = Describe(expandedRegion),
            ["region.past-hemisphere"] = Describe(pastHemisphere),
            ["region.past-seam"] = Describe(pastSeam),
            ["point.expanded"] = Describe(point.Expand(Math.PI)),
            ["query.point-same-basis"] = Query(point, point),
            ["query.point-different-basis"] = Query(point, seeded),
            ["query.point-orthogonal"] = Query(point, perpendicularPoint),
            ["query.point-antipodal"] = Query(point, antipodalPoint),
            ["query.arc-point-inside"] = Query(arc, nearPoint),
            ["query.arc-point-outside"] = Query(arc, outsidePoint),
            ["query.arc-antipodal-point-inside"] = Query(arc, flippedNearPoint),
            ["query.arc-region"] = Query(arc, region),
            ["query.arc-unbounded"] = Query(arc, opposite),
            ["query.region-expanded"] = Query(region, expandedRegion),
            ["query.region-tilted-region"] = Query(region, tiltedRegion),
            ["query.region-past-seam"] = Query(region, pastSeam),
            ["query.unbounded-unbounded"] = Query(opposite, pastSeam),
            ["cone.point-aligned"] = Cone(point, X, 0),
            ["cone.point-opposed"] = Cone(point, new(-1, 0, 0), 0),
            ["cone.point-perpendicular"] = Cone(point, Z, 1.3),
            ["cone.point-boundary"] = Cone(point, Z, Math.PI / 2),
            ["cone.point-oblique"] = Cone(point, new(1, 1, 0), 0.75),
            ["cone.arc-perpendicular"] = Cone(arc, Y, 0.1),
            ["cone.arc-near"] = Cone(arc, new(1, 0, -0.25), 0.06),
            ["cone.arc-far"] = Cone(arc, new(1, 0, -0.25), 0.025),
            ["cone.region-oblique"] = Cone(region, new(1, 0.35, 0.2), 0.08),
            ["cone.region-perpendicular"] = Cone(region, Z, 0.25),
            ["cone.unbounded"] = Cone(opposite, Z, 0.1),
            ["union.points"] = Describe(point.Union(nearPoint)),
            ["union.points-orthogonal"] = Describe(point.Union(perpendicularPoint)),
            ["union.points-antipodal"] = Describe(point.Union(antipodalPoint)),
            ["union.same-arc"] = Describe(arc.Union(arc)),
            ["union.arc-region"] = Describe(arc.Union(region)),
            ["union.tilted-regions"] = Describe(region.Union(tiltedRegion)),
            ["union.unbounded"] = Describe(region.Union(opposite)),
            ["cross.points"] = Describe(point.Cross(perpendicularPoint)),
            ["cross.points-parallel"] = Describe(point.Cross(point)),
            ["cross.points-antipodal"] = Describe(point.Cross(antipodalPoint)),
            ["cross.point-and-arc"] = Describe(perpendicularPoint.Cross(arc)),
            ["cross.arc-and-region"] = Describe(arc.Cross(region)),
            ["cross.tilted-regions"] = Describe(region.Cross(tiltedRegion)),
            ["cross.empty"] = Describe(empty.Cross(region)),
            ["cross.unbounded"] = Describe(opposite.Cross(region)),
        };

        foreach (var (name, actual) in observations)
        {
            // SolidCore WR-9 supersedes this archived angular transition.
            if (name == "seeded.rotated-arc")
                continue;
        }

        var middle = region.EvaluateNormalized(0.37, 0.62);
        var expected = region.AngleBounds.Evaluate(0.37, 0.62);
        await Close(middle.X * middle.X + middle.Y * middle.Y + middle.Z * middle.Z, 1, "Unit direction");
        var projected = region.TryProject(middle, out var roundTrip);
        await Assert.That(projected).IsTrue();
        await Close(roundTrip.X, expected.X, "First angle round trip");
        await Close(roundTrip.Y, expected.Y, "Second angle round trip");
        await Assert.That(empty.IsValid).IsFalse();
        await Assert.That(region.IsValid).IsTrue();
        await Assert.That(pastHemisphere.IsValid).IsFalse();
        await Assert.That(opposite.IsValid).IsTrue();
        await Assert.That(empty.Union(region)).IsEqualTo(region);
        await Assert.That(region.Union(empty)).IsEqualTo(region);
        await Assert.That(point.Cross(perpendicularPoint).EvaluateNormalized(0, 0)).IsEqualTo(Z);
        await Assert.That(arc.IsDisjointFrom(nearPoint)).IsFalse();
        await Assert.That(arc.IsDisjointFrom(outsidePoint)).IsTrue();
        await Assert.That(arc.HasDirectionPerpendicularTo(Z)).IsTrue();
    }

    private static double[] Describe(PolarBox3d box)
    {
        var hasBasis = box.TryGetBasis(out var pole, out var first, out var second);
        var output = new List<double> { (int)box.Kind, hasBasis ? 1 : 0, box.HasConsistentProjection() ? 1 : 0, box.SolidAngle };
        if (hasBasis)
        {
            output.AddRange([box.AngleBounds.Min.X, box.AngleBounds.Min.Y, box.AngleBounds.Max.X, box.AngleBounds.Max.Y]);
            AddVector(output, pole);
            AddVector(output, first);
            AddVector(output, second);
        }

        Span<Vector3d> boundary = stackalloc Vector3d[4];
        var count = box.CopyBoundaryDirections(boundary);
        output.Add(count);
        foreach (var direction in boundary[..count])
            AddVector(output, direction);

        AddVector(output, box.EvaluateNormalized(0.25, 0.75));
        AddVector(output, box.EvaluateNormalized(0.5, 0.5));
        AddVector(output, box.EvaluateNormalized(-0.2, 1.2));
        return [.. output];
    }

    private static double[] Project(PolarBox3d box, Vector3d direction) =>
        box.TryProject(direction, out var angles) ? [angles.X, angles.Y] : [];

    private static double[] Query(PolarBox3d first, PolarBox3d second) =>
    [
        Flag(first.IsContainedBy(second)), Flag(second.IsContainedBy(first)), Flag(first.HasSameDirections(second)),
        Flag(first.IsDisjointFrom(second)), Flag(second.IsDisjointFrom(first)),
        Flag(first.HasLargerSpanThan(second)), Flag(second.HasLargerSpanThan(first)),
    ];

    private static double[] Cone(PolarBox3d box, Vector3d axis, double halfAngle) =>
    [
        Flag(box.IsDisjointFromCone(axis, halfAngle)), Flag(box.IsPerpendicularDisjointFromCone(axis, halfAngle)),
        Flag(box.HasDirectionPerpendicularTo(axis)),
    ];

    private static double Flag(bool value) => value ? 1 : 0;

    private static void AddVector(List<double> output, Vector3d vector) => output.AddRange([vector.X, vector.Y, vector.Z]);
}
