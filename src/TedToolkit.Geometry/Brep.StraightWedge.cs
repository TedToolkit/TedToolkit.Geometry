// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/blend/straight_wedge.rs.

namespace TedToolkit.Geometry;

/// <summary>One planar side of a straight-edge wedge.</summary>
/// <param name="Face">The supporting face.</param>
/// <param name="OutwardNormal">Its outward unit normal at the edge midpoint.</param>
/// <param name="Into">The unit direction from the edge into the face, perpendicular to the edge.</param>
public readonly record struct BrepStraightWedgeSide(BrepFaceId Face, Vector3d OutwardNormal, Vector3d Into);

/// <summary>The directed wedge of a straight edge between two planar material faces.</summary>
/// <param name="Edge">The source edge ID.</param>
/// <param name="StartVertex">The start vertex in the edge's intrinsic direction.</param>
/// <param name="EndVertex">The end vertex in the edge's intrinsic direction.</param>
/// <param name="Start">The start vertex position.</param>
/// <param name="End">The end vertex position.</param>
/// <param name="Along">The unit direction from <paramref name="Start"/> to <paramref name="End"/>.</param>
/// <param name="First">The face whose material loop traverses the edge in its intrinsic direction.</param>
/// <param name="Second">The other face in the material sector.</param>
/// <param name="IsConcave">Whether the space between the faces is outside the material.</param>
public readonly record struct BrepStraightWedge(BrepEdgeId Edge, BrepVertexId StartVertex, BrepVertexId EndVertex,
    Point3d Start, Point3d End, Vector3d Along, BrepStraightWedgeSide First, BrepStraightWedgeSide Second, bool IsConcave);

public sealed partial class Brep
{
    /// <summary>Reads the wedge of a straight edge between two planar material faces.</summary>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <param name="wedge">The wedge geometry on success.</param>
    /// <returns>True when the faces form a corner and no other edge incident to either endpoint is concave.</returns>
    /// <remarks>The guide needs an exact spline representation. It and its endpoint neighbors must each have
    /// one evaluable material sector with two radial occurrences.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    /// <exception cref="ArithmeticException">A required geometric evaluation exceeds double precision.</exception>
    public bool TryGetStraightWedge(BrepEdgeId edge, out BrepStraightWedge wedge)
    {
        wedge = default;
        var guide = RequireEdgeForQuery(edge);
        if (guide.StartVertex is not { } startVertex || guide.EndVertex is not { } endVertex || startVertex == endVertex ||
            !(guide.Interval.Length > 0 && double.IsFinite(guide.Interval.Length)))
            return false;

        var start = GetVertex(startVertex).Point;
        var end = GetVertex(endVertex).Point;
        if (!end.OffsetFrom(start).TryGetLengthAndDirection(out var length, out var along) || !double.IsFinite(length) ||
            !TryReadStraightWedgeMaterial(edge, out var firstUse, out var firstSide, out var secondUse, out var secondSide) ||
            firstUse.Face == secondUse.Face)
            return false;

        var size = GetBounds().Size.Length;
        if (!(size > 0 && double.IsFinite(size)))
            return false;
        var tolerance = Math.Max(size * 1e-9, 1e-9);

        // The native concavity test evaluates the radial predicate on the material side.
        if (!IsStraightWedgeGuide(guide, start, along, tolerance) ||
            !IsPlanarSupport(firstUse.Face, tolerance) || !IsPlanarSupport(secondUse.Face, tolerance) ||
            !IsBlendWedgeMeasurable(edge) || IsRadialSectorConvex(firstUse, firstSide, 10) is not bool concave)
            return false;

        const double square = 1e-9;
        const double corner = 1e-6;
        var midpoint = guide.Interval.Midpoint;
        if (!TryGetEdgeUseBinormal(firstUse, midpoint, firstSide with { IsReversed = !firstSide.IsReversed }, out var first) ||
            !TryGetEdgeUseBinormal(secondUse, midpoint, secondSide with { IsReversed = !secondSide.IsReversed }, out var second))
            return false;
        var n0 = first.FaceNormal;
        var n1 = second.FaceNormal;
        if (!(Math.Abs(n0.Dot(along)) <= square && Math.Abs(n1.Dot(along)) <= square && n0.Cross(n1).Length > corner) ||
            !TryGetInto(n0, n1, out var into0) || !TryGetInto(n1, n0, out var into1))
            return false;

        for (var i = 0; i < Edges.Length; i++)
        {
            if (i == edge.Index)
                continue;
            var adjacent = Edges[i];
            if (adjacent.StartVertex != startVertex && adjacent.StartVertex != endVertex &&
                adjacent.EndVertex != startVertex && adjacent.EndVertex != endVertex)
                continue;
            if (!TryReadStraightWedgeMaterial(new(i), out var use, out var side, out _, out _) ||
                IsRadialSectorConvex(use, side, 10) is not false)
                return false;
        }

        wedge = new(edge, startVertex, endVertex, start, end, along,
            new(firstUse.Face, n0, into0), new(secondUse.Face, n1, into1), concave);
        return true;

        bool TryGetInto(Vector3d normal, Vector3d other, out Vector3d into)
        {
            if (!normal.Cross(along).TryNormalizeDirection(out into))
                return false;
            var lean = into.Dot(other);
            if (!(Math.Abs(lean) >= corner))
                return false;
            if ((lean < 0) == concave)
                into = into.Scale(-1);
            return true;
        }
    }

    private static bool IsStraightWedgeGuide(BrepEdge guide, Point3d start, Vector3d along, double tolerance)
    {
        var curve = guide.Curve;
        var domain = double.IsFinite(curve.DomainStart) && double.IsFinite(curve.DomainEnd)
            ? new ParameterInterval(curve.DomainStart, curve.DomainEnd) : guide.Interval;
        if (BrepCurveGeometry.ReadExactAffineSpline(curve, domain) is not { } spline)
            return false;
        foreach (var control in spline.ControlPoints)
            if (!(control.OffsetFrom(start).Cross(along).Length <= tolerance))
                return false;

        if (spline.ControlPoints.Length == 2)
            return curve.EvaluateJet(domain.Min, SplineKnotSide.Right).FirstDerivative.Length > tolerance;

        var origin = curve.Evaluate(domain.Min);
        if (curve.Evaluate(domain.Max).OffsetFrom(origin).Length < tolerance &&
            curve.Evaluate(domain.Evaluate(.38)).OffsetFrom(origin).Length < tolerance &&
            curve.Evaluate(domain.Evaluate(.62)).OffsetFrom(origin).Length < tolerance)
            return false;

        // Native linearity also rules out a spline of nearly collinear positions whose tangents turn sharply.
        var parallelDot = Math.Cos(Math.PI / 180);
        for (var i = 1; i <= 9; i++)
        {
            var side = i == 9 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var derivative = curve.EvaluateJet(domain.Evaluate(i / 9d), side).FirstDerivative;
            if (derivative.Length <= Line3d.EffectiveZero)
                continue;
            if (!derivative.TryNormalizeDirection(out var tangent) || !(Math.Abs(tangent.Dot(along)) > parallelDot))
                return false;
        }
        return true;
    }

    private bool IsPlanarSupport(BrepFaceId id, double tolerance)
    {
        var face = GetFace(id);
        return face.ProceduralBlend is null && (face.Plane is not null || face.Surface.IsPlanar(tolerance));
    }

    private bool TryReadStraightWedgeMaterial(BrepEdgeId edge, out BrepEdgeUseReference first, out BrepFaceUse firstSide,
        out BrepEdgeUseReference second, out BrepFaceUse secondSide)
    {
        first = second = default;
        firstSide = secondSide = default;
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || !TryReadRadialFaceSides(uses[0].Face, uses[1].Face,
                out var a, out var b, requireMaterial: true))
            return false;
        var aReversed = uses[0].IsUpper ^ a.IsReversed;
        if (aReversed == (uses[1].IsUpper ^ b.IsReversed))
            return false;

        (first, firstSide, second, secondSide) = aReversed ? (uses[1], b, uses[0], a) : (uses[0], a, uses[1], b);
        return true;
    }
}
