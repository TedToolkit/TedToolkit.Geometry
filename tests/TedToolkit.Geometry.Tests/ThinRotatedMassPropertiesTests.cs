// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThinRotatedMassPropertiesTests
{
    private const double OuterRadius = 30_000;
    private const double IntegrationAccuracy = 1e-8;
    private const double RelativeVolumeTolerance = 1e-6;
    private const double RelativeHeightTolerance = 1e-3;

    // The same triangular material section revolved directly isolates the measure from Boolean assembly.
    [Test]
    [Arguments(.001, 0)]
    [Arguments(.001, 1)]
    [Arguments(.001, 2)]
    [Arguments(.00002, 0)]
    [Arguments(.00002, 1)]
    [Arguments(.00002, 2)]
    public async Task Revolved_ring_should_measure_the_same_volume_and_centroid_when_turned(double width, int turn,
        CancellationToken cancellationToken)
    {
        var ring = RevolveRingSection(width);
        await AssertRingMeasurement(ring, width, turn, cancellationToken);
    }

    // The measurement facade uses the same volume integrator after portable reconstruction.
    [Test]
    [Arguments(.001, 1)]
    [Arguments(.00002, 2)]
    public async Task Portable_measurement_should_resolve_the_thin_rotated_ring_volume(double width, int turn)
    {
        var ring = RevolveRingSection(width).Transform(Rotation(turn));
        var measured = BrepOperations.Measure(BrepConverter.ToRecord(ring), IntegrationAccuracy);
        var exact = ExactVolume(width);
        Console.WriteLine(FormattableString.Invariant($"Portable ring width={width:R}, turn={turn}, volume={measured.Volume:R}, exact={exact:R}."));
        await Assert.That(measured.SolidCount).IsEqualTo(1);
        await Assert.That(measured.VoidCount).IsEqualTo(0);
        await Assert.That(measured.Volume).IsEqualTo(exact).Within(RelativeVolumeTolerance * exact);
    }

    // SolidCore's properties.rs::a_shelled_box_is_measured_in_one_pass_square_or_turned.
    // Assemble its same two box boundaries directly to isolate the measure from Boolean classification.
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Direct_nested_hollow_box_should_keep_its_material_volume_and_cavity_when_turned(int turn,
        CancellationToken cancellationToken)
    {
        var frame = Frame3d.Identity.Translate(new(-30, -35, 10));
        var outer = BrepPrimitives.CreateBox(frame, 200, 400, 300);
        var inner = BrepPrimitives.CreateBox(frame.Translate(new(.5, .5, .5)), 199, 399, 299);
        cancellationToken.ThrowIfCancellationRequested();
        var hollow = AssembleHollowBox(outer, inner).Transform(Rotation(turn));
        var exact = 200d * 400 * 300 - 199d * 399 * 299;
        var volume = hollow.GetVolume(IntegrationAccuracy);
        var succeeded = hollow.TryGetMassProperties(1, default, out var properties, IntegrationAccuracy);
        Console.WriteLine(FormattableString.Invariant($"Hollow box turn={turn}, volume={volume:R}, exact={exact:R}, mass volume={properties.Volume:R}."));
        await Assert.That(hollow.IsManifoldSolid).IsTrue();
        await Assert.That(hollow.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(hollow.CheckTopology(cancellationToken)).IsEmpty();
        await Assert.That(volume).IsEqualTo(exact).Within(RelativeVolumeTolerance * exact);
        await Assert.That(succeeded).IsTrue();
        await Assert.That(properties.Volume).IsEqualTo(exact).Within(RelativeVolumeTolerance * exact);
    }

    private static Brep AssembleHollowBox(Brep outer, Brep inner)
    {
        Brep[] boundaries = [outer, inner];
        var stitched = BrepStitcher.StitchAdvanced(boundaries.AsSpan(), 0, new(SplitEdgesAtVertices: false)).Body;
        var record = BrepConverter.ToRecord(stitched);
        var exterior = record.Regions[0];
        var material = record.Regions[1];
        var cavity = record.Regions[2];
        var cavityShell = cavity.Shells.Single().Shell;
        var outsideCavity = exterior.Shells.Single(use => use.Shell == cavityShell);
        // The outside side of the inner box belongs to the surrounding material. Its opposite
        // side is the bounded void, so the inner boundary's volume enters with the opposite sign.
        record = record with
        {
            Regions = [exterior with { Shells = [.. exterior.Shells.Where(use => use.Shell != cavityShell)] },
                material with { Shells = [.. material.Shells, outsideCavity] }, cavity with { IsVoid = true }],
        };
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static async Task AssertRingMeasurement(Brep source, double width, int turn, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var rotation = Rotation(turn);
        var ring = source.Transform(rotation);
        var exact = ExactVolume(width);
        var height = ExactCentroidHeight(width);
        var volume = ring.GetVolume(IntegrationAccuracy);
        var succeeded = ring.TryGetMassProperties(1, default, out var properties, IntegrationAccuracy);
        var projectedCentroid = properties.Centroid.GetSignedProjection(default, rotation.ZAxis);
        Console.WriteLine(FormattableString.Invariant(
            $"Ring width={width:R}, turn={turn}: volume={volume:R}, exact={exact:R}, mass status={succeeded}, mass volume={properties.Volume:R}, axial centroid={projectedCentroid:R}, exact axial centroid={height:R}."));
        await Assert.That(ring.IsManifoldSolid).IsTrue();
        await Assert.That(ring.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(volume).IsEqualTo(exact).Within(RelativeVolumeTolerance * exact);
        await Assert.That(succeeded).IsTrue();
        await Assert.That(properties.Volume).IsEqualTo(exact).Within(RelativeVolumeTolerance * exact);
        await Assert.That(projectedCentroid).IsEqualTo(height).Within(RelativeHeightTolerance * height);
        // Inertia about the cone axis is the radial second moment of the annular sections.
        // It also checks the inverse rotation of the six independent second-moment coefficients.
        var axialInertia = InertiaAboutAxis(properties, rotation.ZAxis);
        var exactInertia = ExactAxialInertia(width);
        await Assert.That(axialInertia).IsEqualTo(exactInertia).Within(RelativeVolumeTolerance * exactInertia);
        if (turn != 0)
        {
            // The native comparison is the centroid's projection onto z's image against the unturned measure.
            await Assert.That(source.TryGetMassProperties(1, default, out var reference, IntegrationAccuracy)).IsTrue();
            await Assert.That(projectedCentroid).IsEqualTo(reference.Centroid.Z).Within(RelativeHeightTolerance * Math.Abs(reference.Centroid.Z));
        }
    }

    private static Brep RevolveRingSection(double width)
    {
        var inner = OuterRadius - width;
        Point3d a = new(inner, 0, 0);
        Point3d b = new(OuterRadius, 0, 0);
        Point3d c = new(inner, 0, 4 * width / 3);
        BSplineCurve[] boundary = [new LineSegment3d(a, b).ToBSplineCurve(), new LineSegment3d(b, c).ToBSplineCurve(),
            new LineSegment3d(c, a).ToBSplineCurve()];
        return BrepPrimitives.CreateRotationalSweep(boundary, default, new(0, 0, 1), 360, tolerance: 1e-9);
    }

    private static double ExactVolume(double width)
    {
        var inner = OuterRadius - width;
        return Math.PI * (4 * inner * width * width / 3 + 4 * width * width * width / 9);
    }

    private static double ExactCentroidHeight(double width)
    {
        var inner = OuterRadius - width;
        // For x = z / h, the section area is pi (2rd(1 - x) + d^2(1 - x)^2), where h = 4d/3.
        return (4 * width / 3) * (inner / 3 + width / 12) / (inner + width / 3);
    }

    private static double ExactAxialInertia(double width)
    {
        var r = OuterRadius - width;
        var d = width;
        return 2 * Math.PI / 3 * (2 * r * r * r * d * d + 2 * r * r * d * d * d + r * d * d * d * d + d * d * d * d * d / 5);
    }

    private static double InertiaAboutAxis(BrepMassProperties properties, Vector3d axis)
    {
        var (x, y, z) = axis;
        var diag = properties.MomentsOfInertia;
        var off = properties.ProductsOfInertia;
        return diag.X * x * x + diag.Y * y * y + diag.Z * z * z - 2 * (off.X * y * z + off.Y * z * x + off.Z * x * y);
    }

    private static Transform3d Rotation(int turn) => turn switch
    {
        0 => Transform3d.Identity,
        1 => new(default, new(1, 0, 0), new(0, .6, -.8), new(0, .8, .6)),
        2 => new(default, new(.6, -.224, .768), new(.8, .168, -.576), new(0, .96, .28)),
        _ => throw new ArgumentOutOfRangeException(nameof(turn)),
    };
}
