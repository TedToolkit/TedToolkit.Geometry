// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the interval root test in solidcore/src/surface/surface/certified_line.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The interval proof for a line within a bounded piece of a spline surface.</summary>
public enum SplineLineIntersectionStatus
{
    /// <summary>The bounds do not decide whether the search region contains a crossing.</summary>
    Undecided,
    /// <summary>No exact intersection lies in the search region.</summary>
    Excluded,
    /// <summary>The search region contains exactly one transverse intersection.</summary>
    UniqueCrossing,
}

/// <summary>A local intersection certificate and the parameter enclosures of a proved crossing.</summary>
/// <param name="Status">The local proof result.</param>
/// <param name="SurfaceParameters">The root's UV enclosure when the status is <see cref="SplineLineIntersectionStatus.UniqueCrossing"/>.</param>
/// <param name="LineParameter">The root's enclosure in the supplied line's parameter, when proved.</param>
public readonly record struct SplineLineIntersectionCertificate(SplineLineIntersectionStatus Status, Bounds2d SurfaceParameters,
    ParameterInterval LineParameter);

public sealed partial class BSplineSurface
{
    /// <summary>Certifies an exact transverse line crossing or excludes it from a single knot patch.</summary>
    /// <param name="line">The line with a finite origin and a finite nonzero direction.</param>
    /// <param name="surfaceRange">A positive UV rectangle within one active knot span on each axis.</param>
    /// <param name="lineRange">A finite positive-width range in the line's original parameter.</param>
    /// <returns>The proof decision and a closed parameter enclosure when a unique crossing exists.</returns>
    /// <remarks>Subdivide boxes spanning knots or giving an undecided result. A crossing at a box edge, a tangency,
    /// or a line segment on the surface can remain undecided. The query uses exact intersections without a distance zone.</remarks>
    public SplineLineIntersectionCertificate CertifyLineIntersection(Line3d line, Bounds2d surfaceRange, ParameterInterval lineRange) =>
        CertifyLineIntersection(line, surfaceRange, lineRange, out _, out _);

    private SplineLineIntersectionCertificate CertifyLineIntersection(Line3d line, Bounds2d surfaceRange, ParameterInterval lineRange,
        out SurfaceCertification.GapSurfaceJet jet, out bool touchesProofBox, bool allowSmoothKnots = false)
    {
        jet = default;
        touchesProofBox = false;
        if (!line.Origin.IsFinite || !line.Direction.IsFinite || line.Direction == default ||
            !(lineRange.Length > 0 && double.IsFinite(lineRange.Length)) ||
            !IsLineProofRange(_knotsU, DegreeU, surfaceRange.Min.X, surfaceRange.Max.X, allowSmoothKnots) ||
            !IsLineProofRange(_knotsV, DegreeV, surfaceRange.Min.Y, surfaceRange.Max.Y, allowSmoothKnots))
            return default;

        Span<RoundedInterval> box =
        [
            new(surfaceRange.Min.X, surfaceRange.Max.X),
            new(surfaceRange.Min.Y, surfaceRange.Max.Y),
            new(lineRange.Min, lineRange.Max),
        ];
        var origin = new RoundedVector3d(line.Origin);
        var direction = new RoundedVector3d(line.Direction);
        if (!SurfaceCertification.TryReadGapSurfaceJet(this, box[0], box[1], 1, out jet, useDifferenceNets: true))
            return default;

        var displacement = jet.Position - origin;
        var value = displacement - direction * box[2];
        if (ExcludesZero(value.X) || ExcludesZero(value.Y) || ExcludesZero(value.Z))
            return new(SplineLineIntersectionStatus.Excluded, default, default);
        if (TryEncloseLineDistances(displacement, line.Direction, out var distances, out var stations) &&
            (distances.Min > 0 || stations.Max < lineRange.Min || stations.Min > lineRange.Max))
            return new(SplineLineIntersectionStatus.Excluded, default, default);

        var middle = surfaceRange.Midpoint;
        Span<double> center = [middle.X, middle.Y, lineRange.Midpoint];
        if (!SurfaceCertification.TryReadGapSurfaceJet(this, center[0], center[1], 1, out var at, useDifferenceNets: true))
            return default;

        // Near a stationary point the centered enclosure can exclude a crossing
        // even when the full control hull overlaps the line.
        var excursion = jet.U * (box[0] - center[0]) + jet.V * (box[1] - center[1]);
        var centeredValue = at.Position - origin + excursion - direction * box[2];
        if (ExcludesZero(centeredValue.X) || ExcludesZero(centeredValue.Y) || ExcludesZero(centeredValue.Z))
            return new(SplineLineIntersectionStatus.Excluded, default, default);

        var inverseSource = new DenseMatrix(3, 3,
        [
            Midpoint(at.U.X), Midpoint(at.V.X), -line.Direction.X,
            Midpoint(at.U.Y), Midpoint(at.V.Y), -line.Direction.Y,
            Midpoint(at.U.Z), Midpoint(at.V.Z), -line.Direction.Z,
        ]);
        if (!inverseSource.TryInvert(out var inverseMatrix))
            return default;
        Span<double> inverse = stackalloc double[9];
        inverseMatrix.CopyTo(inverse);
        Span<RoundedInterval> jacobian =
        [
            jet.U.X, jet.V.X, -line.Direction.X,
            jet.U.Y, jet.V.Y, -line.Direction.Y,
            jet.U.Z, jet.V.Z, -line.Direction.Z,
        ];
        Span<RoundedInterval> contraction = stackalloc RoundedInterval[9];
        if (!(KrawczykRootSolver.GetContraction(inverse, jacobian, 3, contraction) < 1))
            return default;

        var residual = at.Position - origin - direction * center[2];
        Span<RoundedInterval> image = stackalloc RoundedInterval[3];
        KrawczykRootSolver.ComputeImage(center, inverse, [residual.X, residual.Y, residual.Z], contraction, box, image);
        for (var i = 0; i < image.Length; i++)
        {
            if (!image[i].IsFinite)
                return default;
            if (image[i].Low > box[i].High || image[i].High < box[i].Low)
                return new(SplineLineIntersectionStatus.Excluded, default, default);
        }
        if (KrawczykRootSolver.IsStrictlyInside(image, box))
            return new(SplineLineIntersectionStatus.UniqueCrossing, new(image[0].Low, image[1].Low, image[0].High, image[1].High),
                new(image[2].Low, image[2].High));
        touchesProofBox = image[0].Low <= box[0].Low || image[0].High >= box[0].High ||
            image[1].Low <= box[1].Low || image[1].High >= box[1].High;
        return default;

        static bool ExcludesZero(RoundedInterval interval) => interval.Low > 0 || interval.High < 0;
        static double Midpoint(RoundedInterval interval) => double.Lerp(interval.Low, interval.High, .5);
    }

    private static bool IsLineProofRange(ReadOnlySpan<double> knots, int degree, double min, double max, bool allowSmoothKnots)
    {
        var end = knots.Length - degree - 1;
        if (!(knots[degree] <= min && min < max && max <= knots[end] && double.IsFinite(max - min)))
            return false;
        var span = SplineBasis.FindSpan(knots, degree, min);
        return max <= knots[span + 1] ||
            (allowSmoothKnots && !SurfaceCertification.CrossesFirstDerivativeBreak(knots, degree, new(min, max)));
    }
}
