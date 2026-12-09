// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceIsoCurveBoundsTests
{
    private const double Tolerance = 1e-11;

    [Test]
    public async Task Should_enclose_the_native_archived_isocurve_in_its_varying_parameter()
    {
        var reference = await SolidCoreReference.ReadObservations("legacy_surface", "TEDTOOLKIT_LEGACY_SURFACE_REFERENCE");
        var row = reference["iso-surface-be"];
        var bytes = Array.ConvertAll(reference["data-iso-surface-be"], value => checked((byte)value));
        var (curve, consumed) = LegacyCurveReader.Read(bytes, checked((ulong)row[1]), (LegacyDatabaseEncoding)row[0]);

        await Assert.That(consumed).IsEqualTo((int)row[2]);
        var iso = (SurfaceIsoCurve3d)curve;
        await Assert.That((iso.FixedAxis, iso.FixedParameter)).IsEqualTo((SurfaceParameterAxis.U, 3.25));

        // The archived polynomial section is degree one in V. The first and last native stations give every box face.
        var interval = new ParameterInterval(row[3], row[4]);
        var start = ReadPoint(row, 6);
        var end = ReadPoint(row, row.Length - 9);
        await AssertBounds(iso, interval, start, end);
        await AssertBounds(iso.ToBSplineCurve(), interval, start, end);
    }

    [Test]
    public async Task Should_enclose_affine_isocurves_on_full_clipped_and_singleton_intervals()
    {
        var surface = new BSplineSurface(1, 1,
            [new(2, 3, 4), new(2, 9, 12), new(8, 3, 7), new(8, 9, 15)],
            [0, 0, 2, 2], [-1, -1, 3, 3]);
        var isoU = new SurfaceIsoCurve3d(surface, SurfaceParameterAxis.U, .5);
        var isoV = new SurfaceIsoCurve3d(surface, SurfaceParameterAxis.V, -1, SplineKnotSide.Left);

        await AssertBounds(isoU, new(-1, 3), new(3.5, 3, 4.75), new(3.5, 9, 12.75));
        await AssertBounds(isoU, new(0, 2), new(3.5, 4.5, 6.75), new(3.5, 7.5, 10.75));
        await AssertBounds(isoU, new(1), new(3.5, 6, 8.75), new(3.5, 6, 8.75));
        await AssertBounds(isoV, new(0, 2), new(2, 3, 4), new(8, 3, 7));
    }

    private static async Task AssertBounds(ICurve3d curve, ParameterInterval interval, Point3d minimum, Point3d maximum)
    {
        await Assert.That(curve.TryGetTightBounds(interval, Tolerance, out var bounds)).IsTrue();
        await Assert.That(bounds.Min.X).IsEqualTo(minimum.X).Within(Tolerance);
        await Assert.That(bounds.Min.Y).IsEqualTo(minimum.Y).Within(Tolerance);
        await Assert.That(bounds.Min.Z).IsEqualTo(minimum.Z).Within(Tolerance);
        await Assert.That(bounds.Max.X).IsEqualTo(maximum.X).Within(Tolerance);
        await Assert.That(bounds.Max.Y).IsEqualTo(maximum.Y).Within(Tolerance);
        await Assert.That(bounds.Max.Z).IsEqualTo(maximum.Z).Within(Tolerance);
        for (var i = 0; i <= 4; i++)
        {
            var parameter = interval.Evaluate(i / 4d);
            var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
            await Assert.That(bounds.Contains(curve.Evaluate(parameter, side))).IsTrue();
        }
    }

    private static Point3d ReadPoint(double[] row, int position) => new(row[position], row[position + 1], row[position + 2]);
}
