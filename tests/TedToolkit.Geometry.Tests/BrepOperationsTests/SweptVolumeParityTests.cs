// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/swept_volume.rs::{a_box_slid_aslant, a_box_slid_along_its_face}.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptVolumeParityTests
{
    [Test]
    [Arguments(3d, 812d, 542.6189318971692)]
    [Arguments(0d, 632d, 519.4718490564528)]
    public async Task Should_keep_the_six_silhouette_walls_of_the_pinned_box_slides(double dz,
        double volume, double area, CancellationToken cancellationToken)
    {
        // When dz is zero, two walls lie in each of the original cap planes.
        await CheckSlide(Box(), new(8, 5, dz), 12, volume, area, cancellationToken);
    }

    [Test]
    public async Task Should_extend_the_box_toward_negative_x_and_keep_the_starting_end(CancellationToken cancellationToken)
    {
        // The envelope is an 18 by 6 by 4 box, with four walls adjoining the original sides.
        await CheckSlide(Box(), new(-8, 0, 0), 10, 432, 408, cancellationToken);
    }

    // Motion::Slide checks a finite, nonzero displacement. The source planes do
    // not become less distinct when the segment gets longer.
    [Test]
    [Arguments(16777216d, 1e-5)]
    [Arguments(-33554432d, 1e-5)]
    [Arguments(8d, 1e-12)]
    [Arguments(.1, 1e-5)]
    public async Task Should_separate_the_source_scale_from_the_slide_distance(double dx, double tolerance,
        CancellationToken cancellationToken)
    {
        var source = Box() with { Tolerance = tolerance };
        var length = 10 + Math.Abs(dx);
        var record = await CheckSlide(source, new(dx, 0, 0), 10, 24 * length, 48 + 20 * length, cancellationToken);
        await Assert.That(record.Tolerance ?? Brep.DefaultTolerance).IsEqualTo(tolerance);
        await Assert.That(record.Vertices.Max(v => v.Point.X)).IsEqualTo(10 + Math.Max(0, dx));
        await Assert.That(record.Vertices.Min(v => v.Point.X)).IsEqualTo(Math.Min(0, dx));
    }

    [Test]
    public async Task Should_refuse_a_lost_component_outside_the_usual_scale_budget(CancellationToken cancellationToken)
    {
        // At X = 2^16 the requested X step is only a quarter of one ulp.
        // Its ratio to the Y step exceeds the side band, so this requires a
        // coordinate check even though the translated endpoint is distinct.
        var x = Math.ScaleB(1d, 16);
        var dx = Math.ScaleB(1d, -38);
        var source = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, 0, 0)), 10, 6, 4)
            .WithTolerance(1e-12);
        await Assert.That(x + dx).IsEqualTo(x);
        await Assert.That(() => source.SweptVolume(new(dx, Math.ScaleB(1d, -10), 0), cancellationToken))
            .Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(1e-14, 0d, 1e-5)]
    [Arguments(.1, 0d, 1e-12)]
    [Arguments(8d, 5e-13, 1e-12)]
    public async Task Should_reject_unresolved_or_uncertified_translations(double dx, double dz, double tolerance,
        CancellationToken cancellationToken)
    {
        var source = Box() with { Tolerance = tolerance };
        await Assert.That(() => BrepOperations.SweptVolume(source, new(dx, 0, dz), cancellationToken))
            .Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_keep_a_recess_outside_the_convex_route_even_for_a_long_slide(CancellationToken cancellationToken)
    {
        // The 1/64 step is smaller than 2^-43 of the displacement.
        var inset = 6 - 1d / 64;
        var outline = Polygon(new(0, 0), new(6, 0), new(6, inset), new(inset, inset), new(inset, 6), new(0, 6));
        var prism = BrepPrimitives.CreateProfilePrism(new(outline), Frame3d.Identity, 0, 5);
        await Assert.That(() => prism.SweptVolume(new(Math.ScaleB(1d, 38), 0, 0), cancellationToken))
            .Throws<NotSupportedException>();
    }

    // Derived from Motion::side, plane_slid and solidcore-ops::swept_volume::side_inside.
    [Test]
    [Arguments(5e-10)]
    [Arguments(-5e-10)]
    public async Task Should_refuse_a_plane_without_a_decisive_side_outside_the_along_threshold(
        double dz, CancellationToken cancellationToken)
    {
        // Every point has the same normal. The face fails the 1e-12 along test while every
        // sampled point stays inside the 1e-9 side band.
        var source = Box();
        await Assert.That(() => BrepOperations.SweptVolume(source, new(1, 0, dz), cancellationToken))
            .Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_keep_the_full_displacement_when_a_plane_qualifies_as_along(CancellationToken cancellationToken)
    {
        const double dz = 5e-13;
        // Only +X is carried, so the four walls extend the box by one unit.
        var record = await CheckSlide(Box(), new(1, 0, dz), 10, 264, 268, cancellationToken);
        await Assert.That(record.Vertices.Max(v => v.Point.Z)).IsEqualTo(4 + dz);
    }

    [Test]
    public async Task Should_slide_a_triangular_prism_across_its_sloping_side(CancellationToken cancellationToken)
    {
        var triangle = Polygon(new(0, 0), new(4, 0), new(0, 3));
        var body = BrepPrimitives.CreateProfilePrism(new(triangle), Frame3d.Identity, 0, 5);
        // The horizontal section grows from a 3-4-5 triangle to a trapezoid of area 12 and perimeter 16.
        await CheckSlide(BrepConverter.ToRecordWithRadialUses(body), new(2, 0, 0), 9, 60, 104, cancellationToken);
    }

    private static async Task<BrepRecord> CheckSlide(BrepRecord source, Vector3d displacement, int faces, double volume,
        double area, CancellationToken cancellationToken)
    {
        var before = JsonSerializer.Serialize(source);
        var swept = BrepOperations.SweptVolume(source, displacement, cancellationToken);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(swept))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var check = BrepOperations.Check(record, BrepValidationLevel.Full, cancellationToken: cancellationToken);
        await Assert.That(check.IsValid).IsTrue();
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.Faces.Length).IsEqualTo(faces);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid().IsOutward).IsTrue();
        var measured = BrepOperations.Measure(record, 1e-10);
        await Assert.That((measured.SolidCount, measured.VoidCount)).IsEqualTo((1, 0));
        await Assert.That(measured.Volume).IsEqualTo(volume).Within(volume * 1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(area * 1e-6);

        // Volume and area alone cannot distinguish a displacement from its negative.
        await CheckExtent(v => v.Point.X, displacement.X);
        await CheckExtent(v => v.Point.Y, displacement.Y);
        await CheckExtent(v => v.Point.Z, displacement.Z);
        return record;

        async Task CheckExtent(Func<VertexRecord, double> axis, double delta)
        {
            await Assert.That(record.Vertices.Min(axis)).IsEqualTo(source.Vertices.Min(axis) + Math.Min(0, delta)).Within(1e-10);
            await Assert.That(record.Vertices.Max(axis)).IsEqualTo(source.Vertices.Max(axis) + Math.Max(0, delta)).Within(1e-10);
        }
    }

    // These inputs fall outside the managed convex planar route. Native union and curved walls are separate cases.
    [Test]
    [Arguments("concave")]
    [Arguments("hole")]
    [Arguments("sheet")]
    [Arguments("curved")]
    public async Task Should_refuse_shapes_outside_the_planar_convex_envelope(string shape, CancellationToken cancellationToken)
    {
        var body = shape switch
        {
            "concave" => BrepPrimitives.CreateProfilePrism(new(Polygon(new(0, 0), new(6, 0), new(6, 2),
                new(2, 2), new(2, 6), new(0, 6))), Frame3d.Identity, 0, 5),
            "hole" => BrepPrimitives.CreateProfilePrism(new(Polygon(new(0, 0), new(6, 0), new(6, 6), new(0, 6)),
                [Polygon(new(2, 2), new(2, 4), new(4, 4), new(4, 2))]), Frame3d.Identity, 0, 5),
            "sheet" => BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
                new(0, 0, 6, 6)),
            "curved" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5),
            _ => throw new ArgumentOutOfRangeException(nameof(shape)),
        };
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var before = JsonSerializer.Serialize(source);
        await Assert.That(() => BrepOperations.SweptVolume(source, new(2, 1, 3), cancellationToken))
            .Throws<NotSupportedException>();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_reject_a_missing_body_or_an_invalid_slide(CancellationToken cancellationToken)
    {
        await Assert.That(() => BrepOperations.SweptVolume(null!, new(1, 0, 0), cancellationToken)).Throws<ArgumentNullException>();
        var source = Box();
        foreach (var displacement in new Vector3d[] { default, new(1, double.NaN, 0), new(0, 1, double.PositiveInfinity) })
        {
            var error = await Assert.That(() => BrepOperations.SweptVolume(source, displacement, cancellationToken))
                .Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo("displacement");
        }
    }

    [Test]
    public async Task Should_preserve_the_callers_cancellation_token_and_the_source()
    {
        var source = Box();
        var before = JsonSerializer.Serialize(source);
        var token = new CancellationToken(canceled: true);
        var error = await Assert.That(() => BrepOperations.SweptVolume(source, new(8, 5, 3), token))
            .Throws<OperationCanceledException>();
        await Assert.That(error!.CancellationToken).IsEqualTo(token);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static BrepRecord Box() =>
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));

    private static PlanarProfileLoop Polygon(params Point2d[] points) =>
        new([.. points.Select((p, i) => new ProfileLine(p, points[(i + 1) % points.Length]))]);
}
