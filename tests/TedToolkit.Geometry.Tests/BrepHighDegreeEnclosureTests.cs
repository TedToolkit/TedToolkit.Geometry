// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepHighDegreeEnclosureTests
{
    [Test]
    [Arguments("quintic-volume", false, false, false, 0, 25.5)]
    [Arguments("quintic-knots-volume", false, true, false, 0, 25.5)]
    [Arguments("quintic-volume", false, false, true, 0, 25.5)]
    [Arguments("quintic-volume", false, false, false, 600, 25.5)]
    [Arguments("quintic-volume", false, false, false, -600, 25.5)]
    [Arguments("degree17-volume", true, false, false, 0, 25d)]
    public async Task Should_enclose_the_analytic_volume_under_a_higher_degree_rational_roof(string key,
        bool high, bool split, bool tilted, int weightExponent, double exact)
    {
        var native = (await ReadReference())[key];
        var (body, roof) = CreateRoof(high, split, flat: false, weightExponent);
        if (high)
            body = ElevateRoofTrim(body, roof);
        if (tilted)
            body = body.Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6)));
        await Assert.That(body.TryGetVolumeEnclosure(native[0], out var result)).IsTrue();
        await Assert.That(result.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the volume interval was {result.Enclosure.Width:R} wide after {result.Bisections} bisections");
        await Assert.That(result.Enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(result.Enclosure.Width).IsLessThanOrEqualTo(native[0]);
        await CheckBounds(result.Enclosure.Lower, result.Enclosure.Upper, native, exact);
    }

    [Test]
    [Arguments("quintic-area", false)]
    [Arguments("degree17-planar-area", true)]
    public async Task Should_enclose_area_on_higher_degree_rational_charts(string key, bool high)
    {
        var native = (await ReadReference())[key];
        var (body, face) = CreateRoof(high, split: !high, flat: high);
        var expected = high ? 6 : body.GetSurfaceArea(1e-8) - 46;
        await Assert.That(body.TryGetFaceAreaEnclosure([face], native[0], out var area)).IsTrue();
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached)
            .Because($"the area interval was {area.Width:R} wide after {area.Bisections} bisections");
        await CheckBounds(area.Lower, area.Upper, native, expected);
    }

    [Test]
    [Arguments("unclamped-volume", false)]
    [Arguments("unclamped-knots-volume", true)]
    public async Task Should_enclose_the_volume_under_an_unclamped_roof(string key, bool split)
    {
        var native = (await ReadReference())[key];
        var (body, _) = CreateUnclampedRoof(split, flat: false);
        await Assert.That(body.TryGetVolumeEnclosure(native[0], out var volume)).IsTrue();
        await Assert.That(volume.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the volume interval was {volume.Enclosure.Width:R} wide after {volume.Bisections} bisections");
        await CheckBounds(volume.Enclosure.Lower, volume.Enclosure.Upper, native, 26);
    }

    [Test]
    public async Task Should_enclose_only_the_active_area_of_an_unclamped_support()
    {
        var native = (await ReadReference())["unclamped-planar-area"];
        var (body, face) = CreateUnclampedRoof(split: false, flat: true);
        await Assert.That(body.TryGetFaceAreaEnclosure([face], native[0], out var area)).IsTrue();
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached);
        await CheckBounds(area.Lower, area.Upper, native, 6);
    }

    [Test]
    [Arguments("unclamped-knots-volume", false, 26d, .25)]
    [Arguments("quintic-knots-volume", true, 25.5, .35)]
    public async Task Should_enclose_volume_when_trims_extend_beyond_end_knots(string key, bool rational, double exact, double width)
    {
        var (body, face) = rational ? CreateRoof(high: false, split: true, flat: false)
            : CreateUnclampedRoof(split: true, flat: false);
        body = RestrictRoofSupport(body, face);
        await Assert.That(body.TryGetVolumeEnclosure(width, out var volume)).IsTrue();
        await Assert.That(volume.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the volume interval was {volume.Enclosure.Width:R} wide after {volume.Bisections} bisections");
        // The pinned roof uses the full support domain. Insetting the end spans preserves its continuation.
        var native = (await ReadReference())[key];
        await CheckBounds(volume.Enclosure.Lower, volume.Enclosure.Upper, native, exact);
    }

    [Test]
    public async Task Should_enclose_area_all_the_way_to_the_exterior_trims()
    {
        var (body, face) = CreateUnclampedRoof(split: false, flat: true);
        body = RestrictRoofSupport(body, face);
        await Assert.That(body.TryGetFaceAreaEnclosure([face], 1e-6, out var area)).IsTrue();
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached);
        var native = (await ReadReference())["continued-planar-area"];
        await CheckBounds(area.Lower, area.Upper, native, 6);
    }

    [Test]
    public async Task Should_enclose_a_volume_moment_when_the_roof_is_continued()
    {
        var origin = new Point3d(1, 1.5, 4);
        const double meanHeightSquared = 16 + 8d / 3 + .16;
        var expected = 3 * meanHeightSquared - 26 * origin.Z;
        var (body, face) = CreateUnclampedRoof(split: true, flat: false);
        body = RestrictRoofSupport(body, face);
        await Assert.That(body.TryGetVolumeMomentEnclosure(new(0, 0, 1), origin, .5, out var moment)).IsTrue();
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the moment interval was {moment.Width:R} wide after {moment.Bisections} bisections");
        var reference = await ReadReference();
        var native = reference["unclamped-moment-z"];
        var offset = 26 * (reference["unclamped-center"][2] - origin.Z);
        await CheckBounds(moment.Lower, moment.Upper, [native[0], native[1] + offset, native[2] + offset, native[3]], expected);
    }

    [Test]
    public async Task Should_decline_area_when_continuation_crosses_a_rational_pole()
    {
        var (box, index, bounds, start, u, v) = CreateRoofBase();
        Point3d[] controls = [start, start.Along(v, 1), start.Along(u, 1), start.Along(u, 1).Along(v, 1)];
        var a = bounds.U.Evaluate(.375);
        var b = bounds.U.Evaluate(.625);
        var roof = new BSplineSurface(1, 1, controls, [a, a, b, b],
            [bounds.Min.Y, bounds.Min.Y, bounds.Max.Y, bounds.Max.Y], [1, 1, 2, 2]);
        var (body, face) = InstallRoof(box, index, roof);
        await Assert.That(body.TryGetFaceAreaEnclosure([face], .1, out _)).IsFalse();
    }

    [Test]
    public async Task Should_certify_positive_continuation_with_mixed_weight_coefficients()
    {
        var (body, face) = CreateWeightDipRoof(minimum: .0625);
        await Assert.That(body.TryGetFaceAreaEnclosure([face], .2, out var area)).IsTrue();
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached)
            .Because($"the area interval was {area.Width:R} wide after {area.Bisections} bisections");
        var native = (await ReadReference())["continued-weight-dip-area"];
        await CheckBounds(area.Lower, area.Upper, native, 6);
    }

    [Test]
    [Arguments(.5)]
    [Arguments(.75)]
    public async Task Should_pair_volume_lifts_across_the_weight_subdivision(double centerU)
    {
        var (body, _) = CreateWeightDipRoof(minimum: .0625, centerU);
        await Assert.That(body.TryGetVolumeEnclosure(.25, out var volume)).IsTrue();
        await Assert.That(volume.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the volume interval was {volume.Enclosure.Width:R} wide after {volume.Bisections} bisections");
        await Assert.That(volume.Enclosure.Lower).IsLessThanOrEqualTo(24 + 1e-8);
        await Assert.That(volume.Enclosure.Upper).IsGreaterThanOrEqualTo(24 - 1e-8);
        await Assert.That(body.TryGetVolumeMomentEnclosure(new(0, 0, 1), default, .5, out var moment)).IsTrue();
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the moment interval was {moment.Width:R} wide after {moment.Bisections} bisections");
        await Assert.That(moment.Lower).IsLessThanOrEqualTo(48 + 1e-8);
        await Assert.That(moment.Upper).IsGreaterThanOrEqualTo(48 - 1e-8);
    }

    [Test]
    public async Task Should_decline_a_pole_touched_only_at_the_interior_weight_minimum()
    {
        var (body, face) = CreateWeightDipRoof(minimum: 0);
        await Assert.That(body.TryGetFaceAreaEnclosure([face], .2, out _)).IsFalse();
    }

    [Test]
    public async Task Should_enclose_a_moment_on_a_degree17_rational_surface()
    {
        var reference = await ReadReference();
        var native = reference["degree17-moment-z"];
        var center = reference["degree17-center"];
        var origin = new Point3d(center[0], center[1], center[2]);
        const double meanHeightSquared = 16 + 8d / 6 + 272d * 272 * 2 / (31 * 32 * 33 * 30);
        var expected = 3 * meanHeightSquared - 25 * origin.Z;
        var (body, _) = CreateRoof(high: true, split: false, flat: false);
        await Assert.That(body.TryGetVolumeMomentEnclosure(new(0, 0, 1), origin, native[0], out var moment)).IsTrue();
        await Assert.That(moment.StopReason).IsEqualTo(BrepVolumeEnclosureStop.Reached)
            .Because($"the moment interval was {moment.Width:R} wide after {moment.Bisections} bisections");
        await CheckBounds(moment.Lower, moment.Upper, native, expected);
    }

    [Test]
    public async Task Should_enclose_the_area_of_a_disk_with_a_degree17_rational_trim()
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var loops = disk.Loops.ToArray();
        var trim = loops[0].GetTrim(0);
        var circle = (Circle3d)trim.ParameterCurve;
        var curve = circle.ToBSplineCurve().ElevateDegree(17);
        loops[0] = new([trim with { ParameterCurve = curve }]);
        var body = new Brep(disk.Vertices.ToArray(), disk.Edges.ToArray(), loops, disk.Faces.ToArray(),
            disk.Shells.ToArray(), disk.Regions.ToArray(), disk.Tolerance);
        await Assert.That(body.TryGetSurfaceAreaEnclosure(.03, out var area)).IsTrue();
        await Assert.That(area.StopReason).IsEqualTo(BrepAreaEnclosureStop.Reached);
        await Assert.That(area.Lower).IsLessThanOrEqualTo(4 * Math.PI);
        await Assert.That(area.Upper).IsGreaterThanOrEqualTo(4 * Math.PI);
    }

    private static async Task CheckBounds(double lower, double upper, double[] native, double exact)
    {
        const double roundoff = 1e-8;
        await Assert.That(native[3]).IsEqualTo(0);
        await Assert.That(lower).IsLessThanOrEqualTo(exact + roundoff);
        await Assert.That(upper).IsGreaterThanOrEqualTo(exact - roundoff);
        await Assert.That(native[1]).IsLessThanOrEqualTo(exact + roundoff);
        await Assert.That(native[2]).IsGreaterThanOrEqualTo(exact - roundoff);
        await Assert.That(lower).IsLessThanOrEqualTo(native[2]);
        await Assert.That(upper).IsGreaterThanOrEqualTo(native[1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("high_degree_measures", "TEDTOOLKIT_HIGH_DEGREE_MEASURES_REFERENCE");

    private static (Brep Body, BrepFaceId Top) CreateRoof(bool high, bool split, bool flat, int weightExponent = 0)
    {
        var (box, index, bounds, start, u, v) = CreateRoofBase();
        var (p, q, amplitude, heightV) = high ? (17, 2, 272d, .5) : (5, 4, 150d, 1d / 6);
        var controls = new Point3d[(p + 1) * (q + 1)];
        var weights = new double[controls.Length];
        for (var i = 0; i <= p; i++)
        {
            var w = 1 + i / (4d * p);
            var x = (i / (double)p + i * (i - 1) / (4d * p * (p - 1))) / w;
            var bump = i == p - 2 ? 2d / (p * (p - 1)) : i == p - 1 ? 1.25 / p : 0;
            for (var j = 0; j <= q; j++)
            {
                var slot = i * (q + 1) + j;
                var height = j == q / 2 && !flat ? amplitude * bump * heightV / w : 0;
                controls[slot] = start.Along(u, x).Along(v, j / (double)q).Along(new(0, 0, 1), height);
                weights[slot] = Math.ScaleB(w, weightExponent);
            }
        }
        var roof = new BSplineSurface(p, q, controls, Clamped(bounds.U, p), Clamped(bounds.V, q), weights);
        if (split)
            roof = roof.InsertKnotU(bounds.U.Evaluate(.37)).InsertKnotV(bounds.V.Evaluate(.61));
        return InstallRoof(box, index, roof);

        static double[] Clamped(ParameterInterval domain, int degree)
        {
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(0, degree + 1).Fill(domain.Min);
            knots.AsSpan(degree + 1).Fill(domain.Max);
            return knots;
        }
    }

    private static (Brep Body, BrepFaceId Top) CreateUnclampedRoof(bool split, bool flat)
    {
        var (box, index, bounds, start, u, v) = CreateRoofBase();
        var controls = new Point3d[9];
        // On the active span these controls represent 12u(1-u)v(1-v) above the box.
        ReadOnlySpan<double> bump = [-.5, .5, -.5];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                controls[3 * i + j] = start.Along(u, i - .5).Along(v, j - .5)
                    .Along(new(0, 0, 1), flat ? 0 : 12 * bump[i] * bump[j]);
        var roof = BSplineSurface.CreateUnclamped(2, 2, controls, Uniform(bounds.U), Uniform(bounds.V));
        if (split)
            roof = roof.InsertKnotU(bounds.U.Evaluate(.37));
        return InstallRoof(box, index, roof);

        static double[] Uniform(ParameterInterval domain) =>
            Enumerable.Range(-2, 6).Select(i => domain.Min + i * (domain.Max - domain.Min)).ToArray();
    }

    private static (Brep Body, BrepFaceId Top) CreateWeightDipRoof(double minimum, double centerU = .5)
    {
        var (box, index, bounds, start, u, v) = CreateRoofBase();
        const double a = .625;
        const double step = 1 - a;
        var offsetU = a - centerU;
        const double offsetV = a - .5;
        var controls = new Point3d[16];
        var weights = new double[16];
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 4; j++)
        {
            var squareU = Square(i, offsetU);
            var squareV = Square(j, offsetV);
            var w = minimum + squareU + squareV;
            var x = (a + step * First(i)) * (minimum + squareV) + Multiplied(i, offsetU, squareU);
            var y = (a + step * First(j)) * (minimum + squareU) + Multiplied(j, offsetV, squareV);
            var slot = 4 * i + j;
            weights[slot] = w;
            // N = (u W, v W, 0) reproduces the plane. A nonzero height
            // numerator makes the zero of W a genuine, nonremovable pole.
            var height = minimum == 0 ? 1 / w : 0;
            controls[slot] = start.Along(u, x / w).Along(v, y / w).Along(new(0, 0, 1), height);
        }
        var roof = new BSplineSurface(3, 3, controls, Knots(bounds.U), Knots(bounds.V), weights);
        return InstallRoof(box, index, roof);

        static double First(int i) => i / 3d;
        static double Second(int i) => i * (i - 1) / 6d;
        static double Square(int i, double offset) => offset * offset + 2 * offset * step * First(i) + step * step * Second(i);
        static double Multiplied(int i, double offset, double square) => a * square + step * (offset * offset * First(i) +
            2 * offset * step * Second(i) + (i == 3 ? step * step : 0));
        static double[] Knots(ParameterInterval span) =>
            [span.Evaluate(a), span.Evaluate(a), span.Evaluate(a), span.Evaluate(a), span.Max, span.Max, span.Max, span.Max];
    }

    private static (Brep Box, int Top, Bounds2d Bounds, Point3d Start, Vector3d U, Vector3d V) CreateRoofBase()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var index = Array.FindIndex(box.Faces.ToArray(), face => face.NurbsForm.ControlPoints.ToArray().All(point => point.Z == 4));
        var surface = box.Faces[index].NurbsForm;
        var bounds = surface.ActiveSurfaceBounds;
        var start = surface.Evaluate(bounds.Min.X, bounds.Min.Y);
        var u = surface.Evaluate(bounds.Max.X, bounds.Min.Y).OffsetFrom(start);
        var v = surface.Evaluate(bounds.Min.X, bounds.Max.Y).OffsetFrom(start);
        return (box, index, bounds, start, u, v);
    }

    private static (Brep Body, BrepFaceId Top) InstallRoof(Brep box, int index, BSplineSurface roof)
    {
        var faces = box.Faces.ToArray();
        var top = faces[index];
        faces[index] = new(roof, top.Loops.ToArray(), top.FirstSideIsReversed);
        return (new(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), faces, box.Shells.ToArray(),
            box.Regions.ToArray(), box.Tolerance), new(index));
    }

    private static Brep RestrictRoofSupport(Brep body, BrepFaceId face)
    {
        var roof = body.GetFace(face).NurbsForm;
        var bounds = roof.ActiveSurfaceBounds;
        var inset = new Bounds2d(bounds.U.Evaluate(.125), bounds.V.Evaluate(.25),
            bounds.U.Evaluate(.875), bounds.V.Evaluate(.75));
        return InstallRoof(body, face.Index, roof.Extract(inset)).Body;
    }

    private static Brep ElevateRoofTrim(Brep body, BrepFaceId face)
    {
        var loops = body.Loops.ToArray();
        var id = body.GetFace(face).Loops[0];
        var loop = loops[id.Index];
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        var index = Array.FindIndex(trims, trim => trim.ParameterCurve.Evaluate(trim.ParameterCurve.DomainStart).X !=
            trim.ParameterCurve.Evaluate(trim.ParameterCurve.DomainEnd).X);
        var curve = trims[index].ParameterCurve;
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var elevated = BrepCurveGeometry.ReadExactAffineSpline(curve, domain)!.ElevateDegree(5);
        trims[index] = trims[index] with { ParameterCurve = elevated };
        loops[id.Index] = new(trims);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), loops, body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);
    }
}
