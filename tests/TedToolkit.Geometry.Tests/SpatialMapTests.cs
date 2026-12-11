// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the SpaceMap defaults and centred Jacobian contract from solidcore/src/deform.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class SpatialMapTests
{
    [Test]
    public async Task A_point_map_alone_should_supply_no_body_certificate()
    {
        ISpaceMap3d map = new PointMap();
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(map.TryMapPoint(new(1, 2, 3), out var image)).IsTrue();
        await Assert.That(image).IsEqualTo(new Point3d(5, 2, 3));
        await Assert.That(map.TryEncloseMappedBounds(source.GetBounds(), out _)).IsFalse();
        await Assert.That(map.TryEncloseCenteredJet(source.GetBounds(), out _)).IsFalse();
        await Assert.That(source.TryMorphAffine(map, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    [Test]
    [Arguments(0, true)]
    [Arguments(1, false)]
    [Arguments(2, false)]
    [Arguments(3, false)]
    public async Task An_affine_body_requires_three_fixed_columns_zero_slack_and_an_invertible_map(int mode, bool expected)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4).Translate(new(-1, -1.5, -2));
        ISpaceMap3d map = new JetMap(mode);
        await Assert.That(source.TryMorphAffine(map, out var mapped)).IsEqualTo(expected);
        if (!expected)
        {
            await Assert.That(mapped).IsNull();
            return;
        }
        var transformed = mapped!;
        await Assert.That(transformed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(transformed.GetVolume(1e-8)).IsEqualTo(48).Within(1e-8);
        for (var i = 0; i < source.Vertices.Length; i++)
        {
            await Assert.That(map.TryMapPoint(source.Vertices[i].Point, out var point)).IsTrue();
            await Assert.That(transformed.Vertices[i].Point).IsEqualTo(point);
        }
    }

    [Test]
    public async Task A_surface_map_should_bound_displacement_from_the_midpoint_and_refuse_a_clamp_crossing()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var unit = new Bounds2d(0, 0, 1, 1);
        var target = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        ISpaceMap3d map = new SurfaceMorphMap(plane, unit, target, unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        var box = new Bounds3d(.25, .25, 0, .75, .75, .5);
        await Assert.That(map.TryEncloseCenteredJet(box, out var jet)).IsTrue();
        await Assert.That(jet.Slack).IsEqualTo(new Bounds3d(new Point3d(0, 0, 0)));
        await Assert.That(map.TryMapPoint(box.Midpoint, out var center)).IsTrue();
        foreach (var x in new[] { .25, .375, .625, .75 })
        {
            await Assert.That(map.TryMapPoint(new(x, .5, .25), out var image)).IsTrue();
            var slope = (image.Z - center.Z) / (x - box.Midpoint.X);
            await Assert.That(jet.Jacobian.AlongX.Contains(new(1, 0, slope))).IsTrue();
        }
        await Assert.That(map.TryEncloseCenteredJet(new(-.1, .25, 0, .25, .75, .5), out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_when_the_midpoint_image_hides_an_unrepresentable_affine_origin()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, .625, 2, 2).Translate(new(-4, 0, 0));
        var center = source.GetBounds().Midpoint.X;
        var map = new FarMap(center);
        await Assert.That(map.TryMapPoint(new(-4, 0, 0), out var endpoint)).IsTrue();
        await Assert.That(endpoint.X).IsEqualTo(double.BitDecrement(Math.ScaleB(1, 52)));
        await Assert.That(source.TryMorphAffine(map, out var mapped)).IsFalse();
        await Assert.That(mapped).IsNull();
    }

    private sealed class FarMap(double center) : ISpaceMap3d
    {
        public bool TryMapPoint(Point3d point, out Point3d mapped)
        {
            mapped = new(Math.ScaleB(1, 52) + (point.X - center), point.Y, point.Z);
            return mapped.IsFinite;
        }

        public bool TryEncloseCenteredJet(Bounds3d source, out SpaceMapJet3d jet)
        {
            jet = new(new(new Bounds3d(new Point3d(1, 0, 0)), new Bounds3d(new Point3d(0, 1, 0)),
                new Bounds3d(new Point3d(0, 0, 1))), new Bounds3d(new Point3d(0, 0, 0)));
            return true;
        }
    }

    private sealed class PointMap : ISpaceMap3d
    {
        public bool TryMapPoint(Point3d p, out Point3d mapped)
        {
            mapped = new(p.X + 4, p.Y, p.Z);
            return mapped.IsFinite;
        }
    }

    private sealed class JetMap(int mode) : ISpaceMap3d
    {
        public bool TryMapPoint(Point3d p, out Point3d mapped)
        {
            mapped = new(3 - 2 * p.X + p.Y, p.Y - 1, mode == 3 ? 0 : p.Z + 4);
            return mapped.IsFinite;
        }

        public bool TryEncloseCenteredJet(Bounds3d bounds, out SpaceMapJet3d jet)
        {
            var x = mode == 1 ? new Bounds3d(new(-2, 0, 0), new(-1, 0, 0)) : new Bounds3d(new Point3d(-2, 0, 0));
            var y = new Bounds3d(new Point3d(1, 1, 0));
            var z = new Bounds3d(new Point3d(0, 0, mode == 3 ? 0 : 1));
            var slack = mode == 2 ? new Bounds3d(new(-.01, 0, 0), new(.01, 0, 0)) : new Bounds3d(new Point3d(0, 0, 0));
            jet = new(new(x, y, z), slack);
            return true;
        }
    }
}
