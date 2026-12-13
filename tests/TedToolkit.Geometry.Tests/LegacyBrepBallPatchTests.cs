// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class LegacyBrepBallPatchTests
{
    /// <summary>Retains the spherical definition and bounded chart in a typed version 42 B-rep surface row.</summary>
    [Test]
    [Arguments(LegacyDatabaseEncoding.Ascii)]
    [Arguments(LegacyDatabaseEncoding.BinaryLittleEndian)]
    [Arguments(LegacyDatabaseEncoding.BinaryBigEndian)]
    public async Task Should_preserve_a_typed_ball_patch_in_a_legacy_brep_file(LegacyDatabaseEncoding encoding)
    {
        var center = new Point3d(1, 2, 3);
        if (!BrepPrimitives.TryCreateBallCorner(center, 2, [new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)], out var source) ||
            source is null)
            throw new InvalidOperationException("The spherical octant must be representable.");
        var face = source.GetFace(new(0));
        if (face.SurfaceLabel is not BallPatchLabel label || !BallPatchSurface3d.TryCreate(face.NurbsForm, label, out var ball))
            throw new InvalidOperationException("The source face must have a certified sphere.");

        const ulong version = 42;
        var typedSurface = LegacySurfaceWriter.Write(ball, version, encoding);
        var ordinaryFile = LegacyBrepFileWriter.Write(source, encoding);
        await Assert.That(ordinaryFile.AsSpan().EndsWith(typedSurface)).IsTrue();

        // The pinned B-rep writer emits the typed surface as the final geometry row in this one-face file.
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var unlabeled = BrepConverter.ToKernel(record with { Faces = [record.Faces.Single() with { SurfaceLabel = null }] });
        var container = LegacyBrepFileWriter.Write(unlabeled, encoding);
        var splineSurface = LegacySurfaceWriter.Write(face.NurbsForm, version, encoding);
        if (!container.AsSpan().EndsWith(splineSurface))
            throw new InvalidOperationException("The baseline B-rep must end with an ordinary spline surface record.");
        byte[] framedFile = [.. container.AsSpan(0, container.Length - splineSurface.Length), .. typedSurface];

        foreach (var bytes in new[] { ordinaryFile, framedFile })
        {
            var body = LegacyBrepFileReader.Read(bytes, encoding);
            await Assert.That(body.CheckTopology()).IsEmpty();
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
                .IsEqualTo((source.Faces.Length, source.Edges.Length, source.Vertices.Length));
            var roundTrip = body.GetFace(new(0));
            if (!roundTrip.TryGetBallPatch(out var restored))
                throw new InvalidOperationException("The archived spherical definition must remain available.");
            await Assert.That(restored.Label).IsEqualTo(ball.Label);
            await Assert.That(roundTrip.Surface.ActiveSurfaceBounds).IsEqualTo(face.Surface.ActiveSurfaceBounds);
            var domain = face.Surface.ActiveSurfaceBounds;
            var uv = new Point2d(domain.U.Evaluate(.23), domain.V.Evaluate(.41));
            var expected = ball.EvaluateWithDerivatives(uv.X, uv.Y);
            var actual = restored.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-10);
            await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(1e-10);
            await Assert.That(actual.DerivativeV.Subtract(expected.DerivativeV).Length).IsLessThan(1e-10);
            await Assert.That(body.GetSurfaceArea()).IsEqualTo(2 * Math.PI).Within(1e-7);
        }
    }
}
