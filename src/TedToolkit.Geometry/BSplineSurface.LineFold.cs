// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular fold system in solidcore/src/surface/surface/certified_line.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A certified isolated fold of the surface projected perpendicular to a line.</summary>
/// <param name="SurfaceParameters">The UV enclosure of the fold at the line's transverse position.</param>
/// <param name="FootParameters">The projected parameters in the input line's units.</param>
/// <param name="Distances">The perpendicular distances from the fold to the line in model units.</param>
public readonly record struct SplineLineFoldCertificate(Bounds2d SurfaceParameters, ParameterInterval FootParameters,
    ParameterInterval Distances);

public sealed partial class BSplineSurface
{
    /// <summary>Encloses a unique regular fold in the directions perpendicular to a line.</summary>
    /// <param name="line">A finite line with a nonzero direction.</param>
    /// <param name="surfaceRange">A positive UV rectangle within one active knot span on each axis.</param>
    /// <param name="certificate">The projected fold and its perpendicular gap on success.</param>
    /// <returns>True when interval Newton proves a unique fold at the line's transverse position in the supplied rectangle.</returns>
    /// <remarks>The fold can have a positive gap to the line. A degenerate fold or a fold at the boundary can remain undecided.</remarks>
    public bool TryEncloseLineFold(Line3d line, Bounds2d surfaceRange, out SplineLineFoldCertificate certificate)
    {
        certificate = default;
        if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default ||
            !IsLineProofRange(_knotsU, DegreeU, surfaceRange.Min.X, surfaceRange.Max.X, allowSmoothKnots: false) ||
            !IsLineProofRange(_knotsV, DegreeV, surfaceRange.Min.Y, surfaceRange.Max.Y, allowSmoothKnots: false))
            return false;

        Span<RoundedInterval> box = [new(surfaceRange.Min.X, surfaceRange.Max.X), new(surfaceRange.Min.Y, surfaceRange.Max.Y)];
        var middle = surfaceRange.Midpoint;
        if (!SurfaceCertification.TryReadGapSurfaceJet(this, box[0], box[1], 2, out var jet, useDifferenceNets: true) ||
            !SurfaceCertification.TryReadGapSurfaceJet(this, middle.X, middle.Y, 2, out var at, useDifferenceNets: true) ||
            !ReadMidpoint(at.U).Cross(ReadMidpoint(at.V)).TryNormalizeDirection(out var normal))
            return false;

        var origin = new RoundedVector3d(line.Origin);
        var scale = line.Direction.MaximumMagnitude;
        var direction = new RoundedVector3d(((RoundedInterval)line.Direction.X).TightDivide(scale),
            ((RoundedInterval)line.Direction.Y).TightDivide(scale), ((RoundedInterval)line.Direction.Z).TightDivide(scale));
        // Both axes are defined by cross products with the input direction. Their intervals enclose
        // the exact perpendicular axes without relying on a floating-point dot product being zero.
        var lateral = direction.Cross(new RoundedVector3d(normal));
        var transverse = lateral.Cross(direction);
        var (f1, determinant, centerJacobian) = ReadFoldSystem(at, origin, lateral, transverse);
        var preconditionerSource = new DenseMatrix(2, 2,
            [Midpoint(centerJacobian.FirstU), Midpoint(centerJacobian.FirstV),
             Midpoint(centerJacobian.DetU), Midpoint(centerJacobian.DetV)]);
        if (!preconditionerSource.TryInvert(out var preconditioner))
            return false;

        var (_, _, matrix) = ReadFoldSystem(jet, origin, lateral, transverse);
        Span<double> inverse = stackalloc double[4];
        preconditioner.CopyTo(inverse);
        Span<RoundedInterval> contraction = stackalloc RoundedInterval[4];
        var bound = KrawczykRootSolver.GetContraction(inverse, [matrix.FirstU, matrix.FirstV, matrix.DetU, matrix.DetV], 2, contraction);
        if (!(bound < 1))
            return false;

        Span<RoundedInterval> image = stackalloc RoundedInterval[2];
        KrawczykRootSolver.ComputeImage([middle.X, middle.Y], inverse, [f1, determinant], contraction, box, image);
        if (!image[0].IsFinite || !image[1].IsFinite || !KrawczykRootSolver.IsStrictlyInside(image, box))
            return false;

        RefineLineFoldEnclosure(origin, lateral, transverse, inverse, image);
        if (!SurfaceCertification.TryReadGapSurfaceJet(this, image[0], image[1], 0, out var fold, useDifferenceNets: true) ||
            !TryEncloseLineDistances(fold.Position - origin, line.Direction, out var distances, out var feet))
            return false;

        certificate = new(new(image[0].Low, image[1].Low, image[0].High, image[1].High), feet, distances);
        return true;

        static double Midpoint(RoundedInterval interval) => double.Lerp(interval.Low, interval.High, .5);
        static Vector3d ReadMidpoint(RoundedVector3d v) => new(Midpoint(v.X), Midpoint(v.Y), Midpoint(v.Z));
    }

    private void RefineLineFoldEnclosure(RoundedVector3d origin, RoundedVector3d lateral, RoundedVector3d transverse,
        ReadOnlySpan<double> inverse, Span<RoundedInterval> root)
    {
        Span<RoundedInterval> contraction = stackalloc RoundedInterval[4];
        Span<RoundedInterval> image = stackalloc RoundedInterval[2];
        for (var step = 0; step < 6; step++)
        {
            var u = double.Lerp(root[0].Low, root[0].High, .5);
            var v = double.Lerp(root[1].Low, root[1].High, .5);
            if (!SurfaceCertification.TryReadGapSurfaceJet(this, root[0], root[1], 2, out var jet, useDifferenceNets: true) ||
                !SurfaceCertification.TryReadGapSurfaceJet(this, u, v, 1, out var center, useDifferenceNets: true))
                return;

            var (f1, determinant, _) = ReadFoldSystem(center, origin, lateral, transverse);
            var (_, _, matrix) = ReadFoldSystem(jet, origin, lateral, transverse);
            KrawczykRootSolver.GetContraction(inverse, [matrix.FirstU, matrix.FirstV, matrix.DetU, matrix.DetV], 2, contraction);
            KrawczykRootSolver.ComputeImage([u, v], inverse, [f1, determinant], contraction, root, image);
            if (!image[0].IsFinite || !image[1].IsFinite)
                return;

            // Existence is already proved. Each new image can tighten the enclosure by intersection.
            RoundedInterval nextU = new(Math.Max(root[0].Low, image[0].Low), Math.Min(root[0].High, image[0].High));
            RoundedInterval nextV = new(Math.Max(root[1].Low, image[1].Low), Math.Min(root[1].High, image[1].High));
            if (nextU.Low > nextU.High || nextV.Low > nextV.High || (nextU == root[0] && nextV == root[1]))
                return;
            root[0] = nextU;
            root[1] = nextV;
        }
    }

    private static (RoundedInterval First, RoundedInterval Determinant,
        (RoundedInterval FirstU, RoundedInterval FirstV, RoundedInterval DetU, RoundedInterval DetV) Jacobian)
        ReadFoldSystem(SurfaceCertification.GapSurfaceJet jet, RoundedVector3d origin, RoundedVector3d lateral, RoundedVector3d transverse)
    {
        var f1u = lateral.Dot(jet.U);
        var f1v = lateral.Dot(jet.V);
        var f2u = transverse.Dot(jet.U);
        var f2v = transverse.Dot(jet.V);
        var f1uu = lateral.Dot(jet.UU);
        var f1uv = lateral.Dot(jet.UV);
        var f1vv = lateral.Dot(jet.VV);
        var f2uu = transverse.Dot(jet.UU);
        var f2uv = transverse.Dot(jet.UV);
        var f2vv = transverse.Dot(jet.VV);
        var du = f1uu * f2v + f1u * f2uv - f1uv * f2u - f1v * f2uu;
        var dv = f1uv * f2v + f1u * f2vv - f1vv * f2u - f1v * f2uv;
        return (lateral.Dot(jet.Position - origin), f1u * f2v - f1v * f2u, (f1u, f1v, du, dv));
    }
}
