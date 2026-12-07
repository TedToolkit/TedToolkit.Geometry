// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's blend/chamfer_side.rs and the wedge query in two_offsets.rs.

namespace TedToolkit.Geometry;

/// <summary>The two oriented supports at the midpoint of an edge.</summary>
/// <param name="First">The first face in the edge's radial order.</param>
/// <param name="Second">The other incident face.</param>
/// <param name="FirstOutwardNormal">The first outward unit normal.</param>
/// <param name="SecondOutwardNormal">The second outward unit normal.</param>
/// <param name="WedgeAngleRadians">The angle between the inward directions across the two faces, in [0, π].</param>
public readonly record struct BrepChamferSupports(BrepFaceId First, BrepFaceId Second, Vector3d FirstOutwardNormal,
    Vector3d SecondOutwardNormal, double WedgeAngleRadians)
{
    /// <summary>Gets the angle between the outward directions at the edge, in [0, π].</summary>
    public double OutwardNormalAngleRadians => Math.Acos(Math.Clamp(FirstOutwardNormal.Dot(SecondOutwardNormal), -1, 1));
}

/// <summary>An upper enclosure of the widest interior wedge along an entire edge.</summary>
/// <param name="MaximumAngleRadians">The upper bound, in [0, π].</param>
/// <param name="IntervalCount">The number of parameter intervals in the enclosure.</param>
public readonly record struct BrepChamferWedgeBound(double MaximumAngleRadians, int IntervalCount);

public sealed partial class Brep
{
    /// <summary>Evaluates the two outward normals and the interior wedge at the middle of a two-face edge.</summary>
    /// <param name="edge">The edge whose incident faces define the wedge.</param>
    /// <param name="supports">The faces, unit normals, and wedge angle on success.</param>
    /// <returns>True when the two distinct incident faces supply regular directions.</returns>
    /// <remarks>Use the normals' dot products with a preferred direction to choose a chamfer's first face.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    public bool TryGetChamferSupports(BrepEdgeId edge, out BrepChamferSupports supports)
    {
        supports = default;
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !TryReadChamferFaceSides(uses[0].Face, uses[1].Face, out var firstSide, out var secondSide))
            return false;

        var parameter = GetEdge(edge).Interval.Midpoint;
        if (!TryGetEdgeUseBinormal(uses[0], parameter, firstSide, out var first) ||
            !TryGetEdgeUseBinormal(uses[1], parameter, secondSide, out var second))
            return false;
        var angle = Math.Acos(Math.Clamp(first.Binormal.Dot(second.Binormal), -1, 1));
        supports = new(firstSide.Face, secondSide.Face, first.FaceNormal, second.FaceNormal, angle);
        return true;
    }

    /// <summary>Encloses the largest angle between the inward directions across the faces along an edge.</summary>
    /// <param name="edge">The edge with two distinct incident faces.</param>
    /// <param name="maximumCosineGap">The finite positive target gap between the upper cosine bound and its best witness.</param>
    /// <param name="bound">The enclosing angle and parameter interval count on success.</param>
    /// <param name="cancellationToken">A token that cancels the enclosure search.</param>
    /// <returns>True when the edge's trim curves and face normals can supply an enclosure.</returns>
    /// <remarks>The bound remains conservative when the 4,096-interval budget is exhausted before reaching the target gap.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or target gap is invalid.</exception>
    /// <exception cref="OperationCanceledException">The token requested cancellation.</exception>
    public bool TryBoundChamferWedge(BrepEdgeId edge, double maximumCosineGap, out BrepChamferWedgeBound bound,
        CancellationToken cancellationToken = default)
    {
        const int maximumIntervals = 4096;
        if (!(maximumCosineGap > 0 && double.IsFinite(maximumCosineGap)))
            throw new ArgumentOutOfRangeException(nameof(maximumCosineGap));
        cancellationToken.ThrowIfCancellationRequested();
        bound = default;
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !TryReadChamferFaceSides(uses[0].Face, uses[1].Face, out var firstSide, out var secondSide) ||
            (uses[0].IsUpper ^ firstSide.IsReversed) == (uses[1].IsUpper ^ secondSide.IsReversed))
            return false;
        var tolerance = Math.Max(Tolerance, GetEdge(edge).Tolerance);
        if (!TryReadEdgeNormalUse(uses[0], firstSide.IsReversed, tolerance, out var first) ||
            !TryReadEdgeNormalUse(uses[1], secondSide.IsReversed, tolerance, out var second))
            return false;

        var cosineLimit = first.Surface is PlanarSurface3d planeA && second.Surface is BSplineSurface splineB && !second.IsProcedural
            ? BoundPlanarWedgeCosine(planeA, splineB)
            : second.Surface is PlanarSurface3d planeB && first.Surface is BSplineSurface splineA && !first.IsProcedural
                ? BoundPlanarWedgeCosine(planeB, splineA)
                : 1;
        var witness = EncloseCosine(.5, .5);
        if (witness == new RoundedInterval(-cosineLimit, cosineLimit) && cosineLimit == 1)
            return false;
        var least = witness.Low;
        var pieces = new PriorityQueue<ParameterInterval, (double NegativeUpper, double Start)>();
        AddPiece(0, 1);
        while (pieces.TryPeek(out var piece, out var priority))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var upper = -priority.NegativeUpper;
            var middle = piece.Midpoint;
            if (upper - least <= maximumCosineGap || pieces.Count >= maximumIntervals || middle <= piece.Min || middle >= piece.Max)
            {
                var angle = Math.Acos(-upper);
                bound = new(Math.Min(Math.PI, Math.BitIncrement(angle)), pieces.Count);
                return true;
            }
            pieces.Dequeue();
            least = Math.Max(least, EncloseCosine(middle, middle).Low);
            AddPiece(piece.Min, middle);
            AddPiece(middle, piece.Max);
        }
        return false;

        void AddPiece(double start, double end) => pieces.Enqueue(new(start, end), (-EncloseCosine(start, end).High, start));

        RoundedInterval EncloseCosine(double start, double end)
        {
            // Opposite material edge uses make the interior wedge supplementary to the outward normal angle.
            if (first.Enclose(start, end, out var a, out _) != NormalEnclosure.Available ||
                second.Enclose(start, end, out var b, out _) != NormalEnclosure.Available)
                return new(-cosineLimit, cosineLimit);
            var cosine = a.Dot(b) / (a.Length() * b.Length());
            return new(Math.Clamp(cosine.Low, -cosineLimit, cosineLimit), Math.Clamp(cosine.High, -cosineLimit, cosineLimit));
        }
    }

    private static double BoundPlanarWedgeCosine(PlanarSurface3d plane, BSplineSurface spline)
    {
        var normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
        return Math.Min(BoundNormalAcrossRulings(alongU: true), BoundNormalAcrossRulings(alongU: false));

        double BoundNormalAcrossRulings(bool alongU)
        {
            var degree = alongU ? spline.DegreeU : spline.DegreeV;
            var count = alongU ? spline.ControlPointCountU : spline.ControlPointCountV;
            if (degree != 1 || count != 2)
                return 1;
            var across = alongU ? spline.ControlPointCountV : spline.ControlPointCountU;
            RoundedVector3d ruling = default;
            for (var i = 0; i < across; i++)
            {
                var a = alongU ? i : 2 * i;
                var b = a + (alongU ? across : 1);
                if (!spline.Weights.IsEmpty && spline.Weights[a] != spline.Weights[b])
                    return 1;
                var direction = new RoundedVector3d(spline.ControlPoints[b]) - new RoundedVector3d(spline.ControlPoints[a]);
                ruling = i == 0 ? direction : new(ruling.X.Hull(direction.X), ruling.Y.Hull(direction.Y), ruling.Z.Hull(direction.Z));
            }
            // Equal weights along each ruling make the tangent a convex combination of the edge differences.
            // A unit normal perpendicular to that tangent leans along the plane normal at most by its projection into the tangent's normal plane.
            var limit = normal.Cross(ruling).Length() / (normal.Length() * ruling.Length());
            return Math.Min(1, limit.High);
        }
    }

    private bool TryReadChamferFaceSides(BrepFaceId first, BrepFaceId second, out BrepFaceUse a, out BrepFaceUse b)
    {
        if (!TryReadRadialFaceSides(first, second, out a, out b, requireMaterial: true))
            return TryReadRadialFaceSides(first, second, out a, out b);

        // Each material-side use faces into its region, so the complementary uses face outward.
        a = a with { IsReversed = !a.IsReversed };
        b = b with { IsReversed = !b.IsReversed };
        return true;
    }
}
