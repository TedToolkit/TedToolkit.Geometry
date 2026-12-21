// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the stock and opening of the native shell/STEP boundary-move regression.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class AnnularSectorSphericalCutShellTests
{
    [Test]
    public async Task Should_shell_revolved_annular_sector_with_concave_spherical_wall()
    {
        const double tolerance = 1e-5;
        Point3d[] points = [new(5, 0, 0), new(25, 0, 0), new(25, 0, -5), new(5, 0, -5)];
        var profile = Enumerable.Range(0, points.Length).Select(index =>
            new LineSegment3d(points[index], points[(index + 1) % points.Length]).ToBSplineCurve()).ToArray();
        var ring = Exchange(BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 270,
            capEnds: true, tolerance: tolerance));
        var sphere = Exchange(BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(-2.5, 5, -2.5)), 10));
        var stock = Exchange(Brep.Boolean(ring, sphere, BrepBooleanOperation.Difference, tolerance));
        var opening = stock.FindFaceAt(new(0, -15, -2.5), 1e-2);
        await Assert.That(opening.HasValue).IsTrue();

        var shell = stock.Shell(-1, [opening!.Value]);

        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        // Independent polar integration: the inner and outer radii are 6 and 24,
        // the axial bounds -4 and -1, and the closed angular cap shifts by one.
        // Integrate the remaining angular measure after exclusion of the radius-11
        // disk at each axial level. Only the part inside the original sector is removed.
        await Assert.That(stock.GetVolume(relativeTolerance: 1e-7)).IsEqualTo(5911.747288743434).Within(.05);
        await Assert.That(shell.GetVolume(relativeTolerance: 1e-7)).IsEqualTo(2942.956169014103).Within(.05);

        await CheckMaterial(new(20, .5, -2.5), true);
        await CheckMaterial(new(20, 10, -2.5), false);
        await CheckMaterial(new(-.1, -23.5, -2.5), false);
        await CheckMaterial(new(-.1, -24.5, -2.5), true);
        await CheckMaterial(new(-20, 0, -4.5), true);
        await CheckMaterial(new(-2.5, 15.5, -2.5), true);
        await CheckMaterial(new(-2.5, 16.5, -2.5), false);
        await CheckMaterial(new(-2.5, 14.5, -2.5), false);
        await CheckMaterial(new(.1, -15, -2.5), false);

        static Brep Exchange(Brep body) => BrepConverter.ToKernel(BrepConverter.ToRecord(body), validateTopology: true);

        async Task CheckMaterial(Point3d point, bool expected)
        {
            var hit = shell.ClassifyPoint(point, includeBoundary: false, tolerance: tolerance, bodyTolerance: tolerance);
            await Assert.That(hit.Region.HasValue).IsTrue();
            var region = shell.GetRegion(hit.Region!.Value);
            await Assert.That(!region.IsExterior && !region.IsVoid).IsEqualTo(expected);
        }
    }
}
