// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel.rs::Rng and the rectangular sampling path of topology/face/p2.rs::points_in_face_drawing.

namespace TedToolkit.Geometry;

/// <summary>A position and its left-side surface normal at sampled UV coordinates.</summary>
public readonly record struct SurfaceParameterSample(Point2d Parameters, Point3d Point, Vector3d Normal);

public sealed partial class BSplineSurface
{
    /// <summary>Samples a rectangle of the surface in UV column order, dithering V from the supplied seed.</summary>
    /// <param name="domain">A finite parameter rectangle inside the active surface bounds, with each length greater than 1e-12.</param>
    /// <param name="count">The sample count, from zero through 1,048,576.</param>
    /// <param name="seed">The seed for this call. Repeated calls with the same inputs produce the same samples.</param>
    /// <param name="cancellationToken">Cancels the sampling operation.</param>
    /// <remarks>Up to 30 U columns are filled in order. The final occupied column can be partial.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or count is outside the supported range.</exception>
    /// <exception cref="ArithmeticException">A sampled point or normal cannot be resolved.</exception>
    public SurfaceParameterSample[] SampleRectangle(Bounds2d domain, int count,
        ulong seed = KernelSampleRandom.DefaultSeed, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var bounds = ActiveSurfaceBounds;
        if (!(domain.Width > 1e-12 && double.IsFinite(domain.Width) && domain.Height > 1e-12 && double.IsFinite(domain.Height) &&
            domain.Min.X >= bounds.Min.X && domain.Min.Y >= bounds.Min.Y && domain.Max.X <= bounds.Max.X && domain.Max.Y <= bounds.Max.Y))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (count is < 0 or > (1 << 20))
            throw new ArgumentOutOfRangeException(nameof(count));
        if (count == 0)
            return [];
        var result = new SurfaceParameterSample[count];
        var columns = Math.Min(count, 30);
        var rows = (count + columns - 1) / columns;
        var du = domain.Width / (columns + 1);
        var dv = domain.Height / (rows + 1);
        var random = new KernelSampleRandom(seed);
        var index = 0;
        for (var i = 1; i <= columns && index < count; i++)
        {
            var u = domain.Min.X + i * du;
            for (var j = 1; j <= rows && index < count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var v = domain.Min.Y + j * dv;
                if (count > 1)
                    v += random.NextFaceDither() * dv;
                var point = Evaluate(u, v);
                if (!TryEvaluateNormal(u, v, out var normal, SplineKnotSide.Left, SplineKnotSide.Left))
                    throw new ArithmeticException("The sampled parameter has no surface normal.");
                result[index++] = new(new(u, v), point, normal);
            }
        }
        return result;
    }
}

/// <summary>The kernel's reproducible SplitMix64 sampling stream.</summary>
internal struct KernelSampleRandom(ulong seed)
{
    internal const ulong DefaultSeed = 0x5EED5EED5EED5EED;
    private ulong _state = seed;

    internal ulong NextWord()
    {
        unchecked
        {
            var z = _state += 0x9E3779B97F4A7C15;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EB;
            return z ^ (z >> 31);
        }
    }

    internal double NextUnit() => (NextWord() >> 11) * (1.0 / (1UL << 53));
    internal double NextSignedUnit() => 2 * NextUnit() - 1;

    internal double NextFaceDither()
    {
        const double randMax = 2_147_483_647;
        var integer = Math.Floor(NextUnit() * (randMax + 1));
        return (integer - 1_073_741_823) / (1.2 * randMax);
    }
}
