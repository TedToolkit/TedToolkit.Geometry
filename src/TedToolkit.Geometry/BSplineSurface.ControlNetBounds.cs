// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the positional outputs of SmBSplineSurface::CalculateBoundingBox in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Encloses the Cartesian control points in the world axes.</summary>
    /// <param name="padding">A finite, nonnegative amount added to both sides on each world axis.</param>
    /// <returns>The padded bounds of the entire control net.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The padding is invalid.</exception>
    /// <exception cref="ArithmeticException">A padded endpoint exceeds the finite coordinate range.</exception>
    public Bounds3d GetControlNetBounds(double padding = 0)
    {
        ValidatePoleTolerance(padding, nameof(padding));
        var points = ControlPoints;
        var bounds = new Bounds3d(points[0]);
        foreach (var point in points[1..])
            bounds = bounds.Include(point);
        return PadControlNetBounds(bounds, padding);
    }

    /// <summary>Encloses the Cartesian control points in a basis derived from the corner chords or supplied by the caller.</summary>
    /// <param name="orientationHint">An optional independent set of basis directions. The hint's intervals are ignored.</param>
    /// <param name="padding">A finite, nonnegative amount added to both sides on each basis axis.</param>
    /// <returns>The padded box in the selected basis.</returns>
    /// <remarks>The unpadded hint box must improve the geometric volume by more than 1e-12 cubic model units.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The padding is invalid.</exception>
    /// <exception cref="ArgumentException">The hint has a singular or undefined basis.</exception>
    /// <exception cref="ArithmeticException">The box cannot be represented in finite basis coordinates.</exception>
    public PseudoBox3d GetControlNetOrientedBounds(PseudoBox3d? orientationHint = null, double padding = 0)
    {
        ValidatePoleTolerance(padding, nameof(padding));
        var points = ControlPoints;
        var basis = CreateControlNetBasis(ReadControlNetChords(points));
        var bounds = EncloseControlNet(basis, points);
        if (orientationHint is { } hint)
        {
            var (hintFirst, hintSecond, hintThird) = hint.Basis;
            if (!hintFirst.TryNormalizeDirection(out var candidateFirst) || !hintSecond.TryNormalizeDirection(out var candidateSecond) ||
                !hintThird.TryNormalizeDirection(out var candidateThird) ||
                !PseudoBox3d.TryCreate(candidateFirst, candidateSecond, candidateThird, Bounds3d.Empty, out var candidateBasis) ||
                !candidateBasis.TryInvertAbsolute(default, out _))
                throw new ArgumentException("The hint must specify three independent, finite basis directions.", nameof(orientationHint));

            var candidate = EncloseControlNet(candidateBasis, points);
            var improvement = ControlNetVolume(bounds).Subtract(ControlNetVolume(candidate));
            if (improvement.Subtract(ScaledNumber.From(SurfaceEffectiveZero)).Significand > 0)
                bounds = candidate;
        }

        return bounds.WithIntervals(PadControlNetBounds(bounds.Intervals, padding));
    }

    private static PseudoBox3d CreateControlNetBasis((ScaledVector3d U, ScaledVector3d V) chords)
    {
        var (first, second, third) = GetControlNetBasis(chords);
        return PseudoBox3d.TryCreate(first, second, third, Bounds3d.Empty, out var basis) ? basis :
            throw new ArithmeticException("The control-net basis could not be represented.");
    }

    private static Bounds3d PadControlNetBounds(Bounds3d bounds, double padding)
    {
        bounds = bounds.Expand(padding);
        if (!bounds.Min.IsFinite || !bounds.Max.IsFinite)
            throw new ArithmeticException("A padded endpoint exceeds the finite coordinate range.");
        return bounds;
    }

    private static PseudoBox3d EncloseControlNet(PseudoBox3d basis, ReadOnlySpan<Point3d> points)
    {
        var bounds = new Bounds3d(ProjectControlPoint(basis, points[0]));
        foreach (var point in points[1..])
            bounds = bounds.Include(ProjectControlPoint(basis, point));
        return basis.WithIntervals(bounds);
    }

    private static Point3d ProjectControlPoint(PseudoBox3d basis, Point3d point) =>
        basis.TryInvertAbsolute(point, out var coordinates) ? coordinates :
            throw new ArithmeticException("A control point exceeds the finite basis coordinate range.");

    private static ScaledNumber ControlNetVolume(PseudoBox3d box)
    {
        var (first, second, third) = box.Basis;
        var lengths = PositionOffset(box.Intervals.Max, box.Intervals.Min);
        var determinant = ScaledNumber.From(Math.Abs(first.Dot(second.Cross(third))));
        return determinant.Multiply(lengths.X).Multiply(lengths.Y).Multiply(lengths.Z);
    }
}
