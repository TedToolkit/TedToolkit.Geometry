using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SweptCuttingSheetTests
{
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d Center = new(2, -3, 4);
    private static readonly Point3d Start = new(4, -3, 4);
    private static readonly Bounds3d Bounds = new(new Point3d(-2, -4, -7), new Point3d(5, 6, 9));

    [Test]
    [Arguments("mean")]
    [Arguments("override")]
    [Arguments("0.99-degrees")]
    [Arguments("1.01-degrees")]
    [Arguments("missing")]
    [Arguments("explicit-only")]
    [Arguments("canceled")]
    [Arguments("non-finite")]
    public async Task Should_resolve_sweep_directions_using_the_native_nearest_feet_and_crossing_cutoff(string name)
    {
        var native = await ReadNative();
        var x = new Point3d(1, 0, 0);
        CuttingSweepSample3d[] angled =
        [
            new(default, new SweepFaceFoot3d[] { new(new(0, 0, 5), new(1, 0, 0)), new(new(0, 0, 1), new(0, 3, 0)) }),
            new(x, new SweepFaceFoot3d[] { new(x, Z), new(x, new(1, 0, 0)) }),
        ];
        var first = new CuttingSweepSample3d(default, new SweepFaceFoot3d[] { new(default, Z) });
        (CuttingSweepSample3d[] Samples, Vector3d? Request) input = name switch
        {
            "mean" => (angled, null),
            "override" => (angled, new(0, 0, -4)),
            "0.99-degrees" => ([first], Tilt(.99)),
            "1.01-degrees" => ([first], Tilt(1.01)),
            "missing" => ([], null),
            "explicit-only" => ([], new(0, 2, 0)),
            "canceled" => ([first, new(x, new SweepFaceFoot3d[] { new(x, new(0, 0, -1)) })], null),
            _ => ([first], new(double.NaN, 0, 1)),
        };
        var status = SweptCuttingSheet3d.ResolveDirection(input.Samples, out var direction, input.Request);
        await SplineSpaceTests.Match([(int)status, .. Xyz(direction)], native[name], name);
    }

    [Test]
    public async Task Should_sweep_an_oblique_line_into_the_native_left_facing_plane_strip()
    {
        var native = await ReadNative();
        var segment = new SegmentRecord(new(1, 2, 3), new(1, 12, 13));
        await Assert.That(SweptCuttingSheetOperations.TryCreateLineStrip(segment, new(0, 0, 1), out var strip)).IsTrue();
        var frame = strip.Frame;
        await SplineSpaceTests.Match([.. Xyz(frame.Origin), .. Xyz(frame.XAxis), .. Xyz(frame.YAxis), strip.Width],
            native["line-strip"], "oblique line sweep");
        await Assert.That(frame.ZAxis).IsEqualTo(new Vector3d(-1, 0, 0));
        var end = new Point3d(segment.End.X, segment.End.Y, segment.End.Z);
        await Assert.That(frame.ToLocal(end)).IsEqualTo(new Point3d(10, 10, 0));
    }

    [Test]
    [Arguments("positive-arc", .8, 1)]
    [Arguments("negative-arc", -.8, 1)]
    [Arguments("opposite-axis", .8, -1)]
    public async Task Should_match_native_cylindrical_strip_orientation_for_both_senses(string name, double angle, int sweepSign)
    {
        var native = await ReadNative();
        var circle = new CircleRecord(new(2, -3, 4), new(1, 0, 0), new(0, 1, 0), 2);
        await Assert.That(SweptCuttingSheetOperations.TryCreateArcStrip(circle, 0, angle, new(0, 0, sweepSign), out var strip)).IsTrue();
        await SplineSpaceTests.Match([
            .. Xyz(strip.Center), .. Xyz(strip.RadialX), .. Xyz(strip.RadialY), strip.Radius,
            strip.Angles.Min, strip.Angles.Max, Flag(strip.LeftIsInside),
        ], native[name], name);
    }

    [Test]
    public async Task Should_accept_equal_oblique_axes_and_use_spline_pieces_for_tilted_sweeps()
    {
        var native = await ReadNative();
        var axis = new Vector3d(0, 3, 4);
        await Assert.That(SweptCuttingSheet3d.TryCreateArcStrip(Start, Center, axis, .8, axis, out var strip)).IsTrue();
        await SplineSpaceTests.Match([.. Xyz(strip.RadialX), .. Xyz(strip.RadialY), strip.Radius],
            native["tilted-parallel-arc"], "oblique parallel axis");
        await Assert.That(SweptCuttingSheet3d.TryCreateArcStrip(Start, Center, axis, .8, Z, out _)).IsFalse();
        await Assert.That(SweptCuttingSheet3d.TryCreateArcBezierPieces(Start, Center, axis, .8, out var pieces)).IsTrue();
        await Assert.That(SweptCuttingSheet3d.TryCreateBezierSheet(pieces[0].ControlPoints, Z, Bounds, out var sheet)).IsTrue();
        await Assert.That(sheet!.Evaluate(1, .5).OffsetFrom(sheet.Evaluate(0, .5)).Cross(Z).Length).IsLessThan(1e-13);
    }

    [Test]
    [Arguments("quarter-bezier", Math.PI / 2, 1)]
    [Arguments("negative-beziers", -1.6, 2)]
    [Arguments("full-beziers", Math.Tau, 4)]
    public async Task Should_match_native_weighted_arc_controls_and_their_circle(string name, double angle, int count)
    {
        var native = await ReadNative();
        await Assert.That(SweptCuttingSheet3d.TryCreateArcBezierPieces(Start, Center, Z, angle, out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(count);
        await SplineSpaceTests.Match(pieces.SelectMany(piece => ReadNet(piece.ControlPoints)).ToArray(), native[name], name);
        for (var i = 0; i < pieces.Length; i++)
        {
            foreach (var parameter in new[] { 0d, .19, .5, .83, 1 })
            {
                await Assert.That(pieces[i].TryEvaluate(parameter, out var point)).IsTrue();
                var radial = point.OffsetFrom(Center);
                await Assert.That(Math.Abs(radial.Length - 2) + Math.Abs(radial.Z)).IsLessThan(1e-13);
            }
            await Assert.That(pieces[i].TryEvaluate(1, out var end)).IsTrue();
            var (sin, cos) = Math.SinCos((i + 1) * angle / count);
            await Assert.That(end.OffsetFrom(Center.Along(new(cos, sin, 0), 2)).Length).IsLessThan(1e-13);
        }
    }

    [Test]
    public async Task Should_round_trip_the_native_bezier_sheet_and_preserve_its_translation_direction()
    {
        var native = await ReadNative();
        HomogeneousCoordinate3[] controls =
        [
            new(new(0, 0, 0), 1), new(new(1, 1, 0), .5), new(new(3, 0, 1), 1),
        ];
        var direction = new Coordinate3(0, .6, .8);
        await Assert.That(SweptCuttingSheetOperations.TryCreateBezierSheet(controls, direction, Bounds, out var record)).IsTrue();
        var surface = (HomogeneousBSplineSurface)SurfaceConverter.ToKernel(record!);
        await SplineSpaceTests.Match(ReadNet(surface.ControlPoints), native["extruded-rows"], "homogeneous rows");
        var axis = new Vector3d(direction.X, direction.Y, direction.Z);
        var corner = Bounds.Max.OffsetFrom(Bounds.Min);
        foreach (var v in new[] { 0d, .25, .51, 1 })
        {
            var lower = surface.Evaluate(0, v);
            var upper = surface.Evaluate(1, v);
            var span = upper.OffsetFrom(lower);
            await Assert.That(span.Cross(axis).Length).IsLessThan(1e-13);
            await Assert.That(span.Dot(axis)).IsGreaterThanOrEqualTo(corner.Dot(axis));
            await Assert.That(surface.Evaluate(.5, v).OffsetFrom(lower.Midpoint(upper)).Length).IsLessThan(1e-13);
        }
    }

    [Test]
    public async Task Should_match_native_tangent_extension_closure_and_degenerate_sheet_refusals()
    {
        var native = await ReadNative();
        var tangent = new Vector3d(2, 0, 2);
        await Assert.That(SweptCuttingSheet3d.TryExtend(Start, tangent, -2, out var back)).IsTrue();
        await Assert.That(SweptCuttingSheet3d.TryExtendAcrossSweep(Start, tangent, Z, 2, out var across)).IsTrue();
        await SplineSpaceTests.Match([
            SweptCuttingSheet3d.GetExtensionReach(Bounds, Start),
            Flag(SweptCuttingSheet3d.IsClosed(Start, new(4.000000001, -3, 4))),
            Flag(SweptCuttingSheet3d.IsClosed(Start, new(4.0000001, -3, 4))),
            .. Xyz(back), .. Xyz(across),
        ], native["extension"], "extensions");
        await SplineSpaceTests.Match([
            Flag(!SweptCuttingSheet3d.TryCreateLineStrip(new(default, new(0, 0, 1)), Z, out _)),
            Flag(!SweptCuttingSheet3d.TryCreateLineStrip(default, Z, out _)),
            Flag(!SweptCuttingSheet3d.TryCreateArcStrip(Start, Center, Z, Math.PI, new(1e-14, 0, 1), out _)),
            Flag(!SweptCuttingSheet3d.TryCreateArcBezierPieces(Center, Center, Z, Math.PI, out _)),
            Flag(!SweptCuttingSheet3d.TryCreateArcBezierPieces(Start, Center, Z, Math.Tau + 1e-8, out _)),
            Flag(!SweptCuttingSheet3d.TryCreateBezierSheet([new(default, 1), new(Z, 1)], Z, Bounds, out _)),
            Flag(!SweptCuttingSheet3d.TryCreateBezierSheet([new(default, 1), new(new(3, 0, 1), 0)], Z, Bounds, out _)),
            Flag(!SweptCuttingSheet3d.TryExtendAcrossSweep(default, new(1e-11, 0, 1), Z, 3, out _)),
        ], native["refusals"], "refusals");
    }

    [Test]
    [Arguments("turn-square")]
    [Arguments("turn-reversed")]
    [Arguments("turn-repeated")]
    [Arguments("turn-crossing")]
    [Arguments("turn-touch")]
    [Arguments("turn-no-area")]
    public async Task Should_classify_projected_loops_with_the_native_crossing_and_touch_rules(string name)
    {
        var native = await ReadNative();
        var x = new Point3d(1, 0, 0);
        var y = new Point3d(0, 1, 0);
        var corner = new Point3d(1, 1, 2);
        Point3d[] points = name switch
        {
            "turn-repeated" => [default, x, x, corner, y, default],
            "turn-crossing" => [default, new(4, 4, 0), new(0, 4, 0), new(6, 0, 0), default],
            "turn-touch" => [default, new(2.4, 2.4, 0), new(4, 4, 0), new(0, 4, 0), new(6, 0, 0), default],
            "turn-no-area" => [default, x, new(2, 0, 0), default],
            _ => [default, x, corner, y, default],
        };
        var axis = name == "turn-reversed" ? new Vector3d(0, 0, -1) : Z;
        var area = SweptCuttingSheet3d.GetSignedProjectedArea(points, axis);
        var known = SweptCuttingSheet3d.TryGetLoopOrientation(points, axis, out var ccw);
        await SplineSpaceTests.Match([area, known ? ccw ? 1 : -1 : 0], native[name], name);
    }

    private static Vector3d Tilt(double degrees)
    {
        var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
        return new(0, cos, sin);
    }

    private static double[] ReadNet(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var result = new double[4 * controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            var j = 4 * i;
            result[j] = control.Numerator.X;
            result[j + 1] = control.Numerator.Y;
            result[j + 2] = control.Numerator.Z;
            result[j + 3] = control.Weight;
        }
        return result;
    }

    private static double[] Xyz(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Xyz(Vector3d vector) => [vector.X, vector.Y, vector.Z];
    private static double Flag(bool flag) => flag ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("swept_cutting_sheet", "TEDTOOLKIT_SWEPT_CUTTING_SHEET_REFERENCE");
}
