// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays kernel.rs::splitmix64_reference_sequence and the rectangular topology.face_p2 golden projection.

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelSampleRandomTests
{
    [Test]
    public async Task SplitMix64_should_match_the_pinned_words_and_the_top_53_bit_conversion()
    {
        ulong[] words = [0xE220A8397B1DCDAF, 0x6E789E6AA1B965F4, 0x06C45D188009454F];
        var integers = new KernelSampleRandom(0);
        var units = new KernelSampleRandom(0);
        var signed = new KernelSampleRandom(0);
        foreach (var word in words)
        {
            await Assert.That(integers.NextWord()).IsEqualTo(word);
            var fraction = (word >> 11) / 9007199254740992.0;
            await Assert.That(units.NextUnit()).IsEqualTo(fraction);
            await Assert.That(signed.NextSignedUnit()).IsEqualTo(2 * fraction - 1);
        }
    }

    [Test]
    public async Task Plane_samples_should_match_the_saved_rectangular_face_rows_and_restart_the_seed()
    {
        var surface = Plane();
        var bounds = surface.ActiveSurfaceBounds;
        await Assert.That(surface.SampleRectangle(bounds, 0).Length).IsEqualTo(0);
        var one = surface.SampleRectangle(bounds, 1).Single();
        await Assert.That(one).IsEqualTo(new SurfaceParameterSample(default, default, new(0, 0, 1)));
        // topology.face_p2.jsonl projects multi-point rows to U columns and V slots
        // because the C++ and Rust random generators differ. These are its complete
        // U columns for points_plane_2 and points_plane_5; here dv is 1 for both.
        foreach (var columns in new double[][]
                 {
                     [-.33333333333333337, .33333333333333326],
                     [-.6666666666666667, -.33333333333333337, 0, .33333333333333326, .6666666666666665],
                 })
        {
            var samples = surface.SampleRectangle(bounds, columns.Length);
            await Assert.That(samples.Select(s => s.Parameters.X).SequenceEqual(columns)).IsTrue();
            foreach (var sample in samples)
            {
                await Assert.That(Math.Round(sample.Parameters.Y, MidpointRounding.AwayFromZero)).IsEqualTo(0d);
                await Assert.That(Math.Abs(sample.Point.X - sample.Parameters.X) < 2e-14).IsTrue();
                await Assert.That(Math.Abs(sample.Point.Y - sample.Parameters.Y) < 2e-14).IsTrue();
                await Assert.That(sample.Normal).IsEqualTo(new Vector3d(0, 0, 1));
            }
            await Assert.That(samples[0].Parameters.Y).IsEqualTo(.4036102550586733);
            await Assert.That(samples[1].Parameters.Y).IsEqualTo(.3228201357754041);
            await Assert.That(surface.SampleRectangle(bounds, columns.Length, 0)[0].Parameters.Y).IsEqualTo(.31942567376082714);
            await Assert.That(surface.SampleRectangle(bounds, columns.Length).SequenceEqual(samples)).IsTrue();
        }
    }

    [Test]
    public async Task A_face_support_should_fill_each_column_before_starting_the_last_partial_column()
    {
        var face = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4).GetFace(new(0));
        var surface = face.Surface;
        var bounds = surface.ActiveSurfaceBounds;
        var samples = surface.SampleRectangle(bounds, 31, 12345);
        await Assert.That(samples.Length).IsEqualTo(31);
        var columns = samples.GroupBy(s => s.Parameters.X).ToArray();
        await Assert.That(columns.Length).IsEqualTo(16);
        await Assert.That(columns.Take(15).All(column => column.Count() == 2)).IsTrue();
        await Assert.That(columns[^1].Count()).IsEqualTo(1);
        var du = bounds.Width / 31;
        var dv = bounds.Height / 3;
        await Assert.That(samples[0].Parameters.X).IsEqualTo(bounds.Min.X + du);
        await Assert.That(samples[^1].Parameters.X).IsEqualTo(bounds.Min.X + 16 * du);
        await Assert.That(samples[0].Parameters.Y).IsEqualTo((bounds.Min.Y + dv) + -.3057669426651828 * dv);
        await Assert.That(samples.All(sample => sample.Point == surface.Evaluate(sample.Parameters.X, sample.Parameters.Y))).IsTrue();
        var copy = new KernelSampleRandom(ulong.MaxValue);
        var other = copy;
        await Assert.That(copy.NextWord()).IsEqualTo(other.NextWord());
    }

    [Test]
    public async Task Sampling_should_refuse_unresolvable_domains_counts_and_normals()
    {
        var surface = Plane();
        var valid = surface.ActiveSurfaceBounds;
        await Assert.That(() => surface.SampleRectangle(new Bounds2d(default(Point2d), new Point2d(1, 1e-12)), 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.SampleRectangle(new Bounds2d(new Point2d(-2, -1), new Point2d(1, 1)), 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.SampleRectangle(valid, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.SampleRectangle(valid, (1 << 20) + 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.SampleRectangle(valid, 2, cancellationToken: new CancellationToken(true))).Throws<OperationCanceledException>();
        var flat = new BSplineSurface(1, 1, new Point3d[4], [-1, -1, 1, 1], [-1, -1, 1, 1]);
        await Assert.That(() => flat.SampleRectangle(valid, 1)).Throws<ArithmeticException>();
    }

    private static BSplineSurface Plane() => new(1, 1,
        [new(-1, -1, 0), new(-1, 1, 0), new(1, -1, 0), new(1, 1, 0)],
        [-1, -1, 1, 1], [-1, -1, 1, 1]);
}
