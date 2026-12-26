using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

// Closed-form cases from surface/offset_wall_tests.rs with the native alignment and measurement thresholds.
internal sealed class OffsetWallParityTests
{
    [Test]
    public async Task Should_read_the_native_plane_and_cylinder_distances_through_the_public_records()
    {
        var plate = BrepPrimitives.CreateBox(default, 10, 10, 4);
        var record = BrepConverter.ToRecord(plate);
        await Assert.That(BrepOperations.GetAnalyticOffsetThickness(record, new(0), record, new(1)) ?? -1).IsEqualTo(4d);
        var relation = BrepOperations.GetAnalyticOffsetRelation(record, new(0), record, new(1), 4, .1);
        await Assert.That(relation?.Thickness ?? -1).IsEqualTo(4d);
        await Assert.That(relation?.Bound ?? -1).IsEqualTo(0d);
        await Assert.That(plate.GetAnalyticOffsetThickness(new(0), plate, new(2))).IsNull();

        var outer = BrepPrimitives.CreateCylinder(default, 10, 10);
        var inner = BrepPrimitives.CreateCylinder(default, 7, 10);
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), inner, new(0)) ?? -1).IsEqualTo(3d);
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), plate, new(0))).IsNull();
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), outer, new(0))).IsNull();
    }

    [Test]
    public async Task Should_include_the_concentricity_error_and_compare_the_reading_separately()
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var outer = BrepPrimitives.CreateSphere(frame, 20);
        var inner = BrepPrimitives.CreateSphere(frame, 18);
        var exact = outer.GetAnalyticOffsetRelation(new(0), inner, new(0), 2, .1);
        await Assert.That(exact?.Thickness ?? -1).IsEqualTo(2d);
        await Assert.That(exact?.Bound ?? -1).IsEqualTo(0d);
        var moved = BrepPrimitives.CreateSphere(frame.Translate(new(.5, 0, 0)), 18);
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), moved, new(0))).IsNull();
        var nudged = BrepPrimitives.CreateSphere(frame.Translate(new(5e-6, 0, 0)), 18);
        var aligned = outer.GetAnalyticOffsetRelation(new(0), nudged, new(0), 2, .1);
        await Assert.That(aligned?.Thickness ?? -1).IsEqualTo(2d);
        await Assert.That(aligned?.Bound ?? -1).IsEqualTo(5e-6).Within(1e-9);
        await Assert.That(outer.GetAnalyticOffsetRelation(new(0), nudged, new(0), 2, 4e-6)).IsNull();
        await Assert.That(outer.GetAnalyticOffsetRelation(new(0), inner, new(0), 2.25, .1)).IsNull();
    }

    [Test]
    public async Task Should_compare_cone_radii_at_one_station_and_accept_opposite_axis_directions()
    {
        const double angle = Math.PI / 6;
        var rise = 10 * Math.Tan(angle);
        var first = BrepPrimitives.CreateCone(default, 10, 10 + rise, 10);
        var second = BrepPrimitives.CreateCone(default, 12, 12 + rise, 10);
        var expected = 2 * Math.Cos(angle);
        await Assert.That(first.GetAnalyticOffsetThickness(new(0), second, new(0)) ?? -1).IsEqualTo(expected).Within(1e-12);
        var different = BrepPrimitives.CreateCone(default, 12, 12 + 10 * Math.Tan(angle + .1), 10);
        await Assert.That(first.GetAnalyticOffsetThickness(new(0), different, new(0))).IsNull();

        Frame3d.TryCreate(new(0, 0, 10), new(1, 0, 0), new(0, -1, 0), out var reversed);
        var flipped = BrepPrimitives.CreateCone(reversed, 12 + rise, 12, 10);
        await Assert.That(first.GetAnalyticOffsetThickness(new(0), flipped, new(0)) ?? -1).IsEqualTo(expected).Within(1e-12);
    }

    [Test]
    public async Task Should_require_the_same_ring_for_toroidal_offsets()
    {
        var outer = BrepPrimitives.CreateTorus(default, 30, 8);
        var inner = BrepPrimitives.CreateTorus(default, 30, 6);
        var other = BrepPrimitives.CreateTorus(default, 31, 6);
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), inner, new(0)) ?? -1).IsEqualTo(2d);
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), other, new(0))).IsNull();
    }

    [Test]
    public async Task Should_enclose_angular_drift_over_the_face_charts_and_refuse_excess_tilt()
    {
        var outer = BrepPrimitives.CreateCylinder(default, 10, 10);
        var inner = Tilted(.001);
        var relation = outer.GetAnalyticOffsetRelation(new(0), inner, new(0), 3, .1);
        await Assert.That(relation?.Thickness ?? -1).IsEqualTo(3d);
        await Assert.That(relation?.Bound ?? -1).IsGreaterThan(.009);
        await Assert.That(outer.GetAnalyticOffsetRelation(new(0), inner, new(0), 3, .001)).IsNull();
        await Assert.That(outer.GetAnalyticOffsetThickness(new(0), Tilted(.01), new(0))).IsNull();

        static Brep Tilted(double angle)
        {
            Frame3d.TryCreate(default, new(1, 0, 0), new(0, Math.Cos(angle), Math.Sin(angle)), out var frame);
            return BrepPrimitives.CreateCylinder(frame, 7, 10);
        }
    }

    [Test]
    public async Task Should_reject_a_sub_zone_gap_and_invalid_relation_inputs()
    {
        var sheet = BrepPrimitives.CreateBox(default, 10, 10, 4);
        var thin = BrepPrimitives.CreateBox(default, 10, 10, 1e-5);
        await Assert.That(thin.GetAnalyticOffsetThickness(new(0), thin, new(1))).IsNull();
        await Assert.That(() => sheet.GetAnalyticOffsetRelation(new(0), sheet, new(1), double.NaN, .1))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.GetAnalyticOffsetRelation(new(0), sheet, new(1), 4, 0))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_revolve_the_concentric_mid_sphere_from_the_outward_use_and_keep_the_sheet_record()
    {
        // offset_wall_tests.rs::a_sphere_walls_mid_surface_is_the_concentric_sphere_through_the_mid_point
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var body = BrepPrimitives.CreateSphere(frame, 20);
        var wall = BrepOperations.CreateAnalyticWallMidSurface(BrepConverter.ToRecord(body), new(0), [], new(1, 13.4, 18.2), 2)
            ?? throw new InvalidOperationException("The concentric wall must produce a sheet.");
        var sheet = BrepConverter.ToKernel(wall.Sheet, validateTopology: true);
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.GetMaterialCensus()).IsEqualTo((0, 1));
        await Assert.That(wall.Midpoint.X).IsEqualTo(1d).Within(1e-10);
        await Assert.That(wall.Midpoint.Y).IsEqualTo(13.4).Within(1e-10);
        await Assert.That(wall.Midpoint.Z).IsEqualTo(18.2).Within(1e-10);
        var sphere = sheet.GetFace(new(0)).SurfaceLabel as SphereFaceLabel;
        await Assert.That(sphere?.Radius ?? -1).IsEqualTo(19d).Within(1e-10);
    }

    [Test]
    public async Task Should_keep_the_cylinder_sheet_open_and_include_the_selected_span()
    {
        var tube = BrepPrimitives.CreateCylinder(default, 10, 20);
        var wall = tube.CreateAnalyticWallMidSurface(new(0), [new(1), new(2)], new(9, 0, 10), 2)
            ?? throw new InvalidOperationException("The analytic tube must yield a mid-cylinder.");
        await Assert.That(wall.Midpoint.X).IsEqualTo(9d).Within(1e-12);
        await Assert.That(wall.Midpoint.Z).IsEqualTo(10d).Within(1e-12);
        var support = wall.Sheet.GetFace(new(0)).SurfaceLabel as CylinderFaceLabel;
        await Assert.That(support?.Radius ?? -1).IsEqualTo(9d).Within(1e-12);
        await Assert.That(wall.Sheet.IsManifoldSolid).IsFalse();
        await Assert.That(wall.Sheet.CheckTopology().Length).IsEqualTo(0);
        var bounds = wall.Sheet.GetBounds(modelTolerance: 0);
        await Assert.That(bounds.Min.Z).IsEqualTo(-2d).Within(1e-4);
        await Assert.That(bounds.Max.Z).IsEqualTo(22d).Within(1e-4);
    }

    [Test]
    public async Task Should_project_each_rim_separately_on_a_tilted_axis()
    {
        Frame3d.TryCreate(default, new(0, 1, 0), new(-1, 0, 1), out var frame);
        var tube = BrepPrimitives.CreateCylinder(frame, 10, 20);
        var detached = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(100, 0, -100)), 2, 2, 2);
        var stock = BrepStitcher.Compose([tube, detached]);
        var probe = frame.ToWorld(new Point3d(9, 0, 10));
        var local = stock.CreateAnalyticWallMidSurface(new(0), [], probe, 2)
            ?? throw new InvalidOperationException("The oblique cylindrical wall should be resolved.");
        var expanded = stock.CreateAnalyticWallMidSurface(new(0), [new(3)], probe, 2)
            ?? throw new InvalidOperationException("The rim can be projected on the wall axis.");
        // Both stations of the distant face lie within the tube span. Mixing the maximum X
        // of one box with the maximum Z of the other would extend it by more than 50.
        await Assert.That(expanded.Sheet.GetBounds()).IsEqualTo(local.Sheet.GetBounds());
    }

    [Test]
    public async Task Should_retain_the_cone_angle_and_stop_at_the_shifted_apex()
    {
        // Native frustum radius 20 at zero and slope -1/3. A unit-thick wall moves
        // the radius at any fixed station inward by sqrt(10)/6.
        var cone = BrepPrimitives.CreateCone(default, 20, 10, 30);
        var inset = Math.Sqrt(10) / 6;
        var wall = cone.CreateAnalyticWallMidSurface(new(0), [], new(15 - inset, 0, 15), 1)
            ?? throw new InvalidOperationException("The coaxial cone must have a mid-surface.");
        await Assert.That(wall.Midpoint.X).IsEqualTo(15 - inset).Within(1e-10);
        await Assert.That(wall.Midpoint.Z).IsEqualTo(15d).Within(1e-10);
        var profile = wall.Sheet.GetFace(new(0)).SurfaceLabel as ConeFaceLabel;
        await Assert.That(profile?.HalfAngleRadians ?? -1).IsEqualTo(Math.Atan(-1d / 3)).Within(1e-12);
        var bounds = wall.Sheet.GetBounds(modelTolerance: 0);
        await Assert.That(bounds.Min.Z).IsEqualTo(-1d).Within(1e-4);
        await Assert.That(bounds.Max.Z).IsEqualTo(31d).Within(1e-4);

        var longCone = BrepPrimitives.CreateCone(default, 20, 0, 60);
        var clipped = longCone.CreateAnalyticWallMidSurface(new(0), [], new(15 - inset, 0, 15), 1)
            ?? throw new InvalidOperationException("The generator should stop at the apex.");
        await Assert.That(clipped.Sheet.GetBounds(modelTolerance: 0).Max.Z).IsEqualTo(3 * (20 - inset)).Within(1e-9);
    }

    [Test]
    public async Task Should_read_the_tube_circle_through_the_torus_midpoint()
    {
        var placement = Frame3d.Identity.Translate(new(0, 0, -2));
        var body = BrepPrimitives.CreateTorus(placement, 30, 8);
        var y = 30 + Math.Sqrt(40);
        var wall = body.CreateAnalyticWallMidSurface(new(0), [], new(0, y, 1), 2)
            ?? throw new InvalidOperationException("The toroidal wall must yield its middle tube.");
        await Assert.That(wall.Midpoint.Y).IsEqualTo(y).Within(1e-10);
        await Assert.That(wall.Midpoint.Z).IsEqualTo(1d).Within(1e-10);
        var torus = wall.Sheet.GetFace(new(0)).SurfaceLabel as TorusFaceLabel;
        await Assert.That(torus?.MajorRadius ?? -1).IsEqualTo(30d);
        await Assert.That(torus?.MinorRadius ?? -1).IsEqualTo(7d).Within(1e-10);
        await Assert.That(wall.Sheet.IsManifoldSolid).IsFalse();
        var roundTrip = BrepConverter.ToKernel(BrepConverter.ToRecord(wall.Sheet), validateTopology: true);
        await Assert.That(roundTrip.GetMaterialCensus()).IsEqualTo((0, 1));
        var carried = roundTrip.GetFace(new(0)).SurfaceLabel as TorusFaceLabel;
        await Assert.That(carried?.MajorRadius ?? -1).IsEqualTo(30d);
        await Assert.That(carried?.MinorRadius ?? -1).IsEqualTo(7d).Within(1e-10);
    }

    [Test]
    public async Task Should_refuse_a_plane_collapsed_midpoint_and_nonpositive_thickness()
    {
        var block = BrepPrimitives.CreateBox(default, 10, 10, 4);
        await Assert.That(block.CreateAnalyticWallMidSurface(new(0), [], new(1, 2, 2), 4)).IsNull();
        var ball = BrepPrimitives.CreateSphere(default, 20);
        await Assert.That(ball.CreateAnalyticWallMidSurface(new(0), [], new(19, 0, 0), 40)).IsNull();
        await Assert.That(() => ball.CreateAnalyticWallMidSurface(new(0), [], new(19, 0, 0), 0))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ball.CreateAnalyticWallMidSurface(new(0), [new(1)], new(19, 0, 0), 2))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ball.CreateAnalyticWallMidSurface(new(0), [], new(double.NaN, 0, 0), 2))
            .Throws<ArgumentOutOfRangeException>();
    }
}
