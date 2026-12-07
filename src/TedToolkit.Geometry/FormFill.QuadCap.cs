// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_fill/quad_cap.rs and the frame in eval/planar_tensor.rs.

namespace TedToolkit.Geometry;

/// <summary>An exact curve on a specified share of one directed cap side.</summary>
/// <param name="Start">The inclusive start in the side's unit interval.</param>
/// <param name="End">The end in the side's unit interval, strictly greater than the start.</param>
/// <param name="Curve">A clamped unit-domain spline with finite positive homogeneous weights.</param>
public readonly record struct QuadCapPiece(double Start, double End, HomogeneousBSplineCurve Curve);

/// <summary>The chart support and its exact directed boundary reference.</summary>
/// <param name="BoundaryReference">The tensor with the assembled rim in its boundary rows.</param>
/// <param name="Plane">The support plane for a simple planar rim, or null when the tensor itself is regular.</param>
/// <remarks>When a plane is supplied, its face uses the projected rim as trims. The interior of the reference tensor may fold.</remarks>
public sealed record QuadCapSupport(HomogeneousBSplineSurface BoundaryReference, PlanarSurface3d? Plane);

public static partial class FormFill
{
    private const int MaximumCapPieces = 64;
    private const int MaximumCapAxisControls = 256;

    /// <summary>Builds a regular tensor cap bounded by four directed sides.</summary>
    /// <param name="bottom">The pieces from the lower left to the lower right.</param>
    /// <param name="right">The pieces from the lower right to the upper right.</param>
    /// <param name="top">The pieces from the upper right to the upper left.</param>
    /// <param name="left">The pieces from the upper left to the lower left.</param>
    /// <returns>The positive-weight tensor chart, with each side retaining its supplied parameter share.</returns>
    /// <exception cref="ArgumentException">The sides fail to define a compatible closed rim of at most 64 pieces.</exception>
    /// <exception cref="NotSupportedException">Compatibility would require elevating a lower-degree curve with multiple knot spans.</exception>
    /// <exception cref="ArithmeticException">The tensor is invalid, exceeds the proof limits or cannot be certified regular.</exception>
    public static HomogeneousBSplineSurface CreateQuadCap(ReadOnlySpan<QuadCapPiece> bottom, ReadOnlySpan<QuadCapPiece> right,
        ReadOnlySpan<QuadCapPiece> top, ReadOnlySpan<QuadCapPiece> left)
    {
        var support = GetQuadCapSupport(bottom, right, top, left);
        return support.Plane is null ? support.BoundaryReference :
            throw new ArithmeticException("The quad cap rim has planar support but its tensor is not certified regular.");
    }

    /// <summary>Selects a certified tensor chart or a plane bounded by the same four directed sides.</summary>
    /// <param name="bottom">The pieces from the lower left to the lower right.</param>
    /// <param name="right">The pieces from the lower right to the upper right.</param>
    /// <param name="top">The pieces from the upper right to the upper left.</param>
    /// <param name="left">The pieces from the upper left to the lower left.</param>
    /// <returns>The support and the assembled boundary reference.</returns>
    /// <exception cref="ArgumentException">The sides fail to define a compatible closed rim of at most 64 pieces.</exception>
    /// <exception cref="NotSupportedException">Compatibility would require elevating a lower-degree curve with multiple knot spans.</exception>
    /// <exception cref="ArithmeticException">The chart is invalid, exceeds the proof limits or has no certified support.</exception>
    public static QuadCapSupport GetQuadCapSupport(ReadOnlySpan<QuadCapPiece> bottom, ReadOnlySpan<QuadCapPiece> right,
        ReadOnlySpan<QuadCapPiece> top, ReadOnlySpan<QuadCapPiece> left)
    {
        if (bottom.IsEmpty || right.IsEmpty || top.IsEmpty || left.IsEmpty ||
            (long)bottom.Length + right.Length + top.Length + left.Length > MaximumCapPieces)
            throw new ArgumentException("The cap requires four complete sides with at most 64 pieces in total.");

        HomogeneousPoint3d? first = null;
        HomogeneousPoint3d? previous = null;
        var b = AssembleSide(bottom, false, ref first, ref previous);
        var r = AssembleSide(right, false, ref first, ref previous);
        var t = AssembleSide(top, true, ref first, ref previous);
        var l = AssembleSide(left, true, ref first, ref previous);
        if (!CompatibleCorner(first!.Value, previous!.Value))
            throw new ArgumentException("The cap rim fails to close in position and weight.");

        var u = GetCommonSideSpace(b.Space, t.Space);
        var v = GetCommonSideSpace(l.Space, r.Space);
        var patch = CreateCoonsPatch(u, v, b.Space.Embed(b.Points, u), t.Space.Embed(t.Points, u),
            l.Space.Embed(l.Points, v), r.Space.Embed(r.Points, v));
        var controls = new HomogeneousPoint3d[patch.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            // Preserve the projection and reweighting performed by the native Coons patch.
            var weight = patch.Weights.IsEmpty ? 1 : patch.Weights[i];
            controls[i] = new(patch.ControlPoints[i].OffsetFrom(default).Scale(weight), weight);
            if (!controls[i].Numerator.IsFinite || !controls[i].TryGetCartesianPoint(out _))
                throw new ArithmeticException("The cap contains a nonfinite homogeneous control.");
        }

        var tensor = new HomogeneousBSplineSurface(u.Degree, v.Degree, controls, u.Knots, v.Knots);
        if (CertifyRegularity(tensor))
            return new(tensor, null);
        return GetSimplePlanarRim(tensor, u.ControlCount, v.ControlCount) is { } plane
            ? new(tensor, plane)
            : throw new ArithmeticException("The quad cap has no conservative support certificate.");
    }

    /// <summary>Checks a positive-weight tensor chart for local regularity and directed knot seams.</summary>
    /// <param name="surface">A clamped spline with degrees from 1 through 16 and continuous interior knot joins.</param>
    /// <returns>True when every open patch and seam is certified. A singularity or an unresolved sign returns false.</returns>
    /// <remarks>Exactly zero normals are allowed only at the four chart corners. The certificate covers local regularity.</remarks>
    /// <exception cref="ArgumentException">The spline space or a homogeneous weight is invalid.</exception>
    /// <exception cref="ArithmeticException">The coefficient, grid or proof work limits are exceeded.</exception>
    public static bool CertifyRegularity(HomogeneousBSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return BSplineSurface.CertifyFormFillRegularity(surface);
    }

    private static (SplineSpace Space, HomogeneousPoint3d[] Points) AssembleSide(ReadOnlySpan<QuadCapPiece> pieces,
        bool reverse, ref HomogeneousPoint3d? first, ref HomogeneousPoint3d? previous)
    {
        var degree = 0;
        foreach (var piece in pieces)
            degree = Math.Max(degree, (piece.Curve ?? throw new ArgumentException("A cap piece has no curve.")).Degree);
        if (degree is < 1 or > SplineSpace.MaximumDegree)
            throw new ArgumentException("The cap side degree must be between 1 and 16.");

        var knots = new List<double>();
        var points = new List<HomogeneousPoint3d>();
        knots.AddRange(Enumerable.Repeat(0d, degree + 1));
        var end = 0d;
        for (var pieceIndex = 0; pieceIndex < pieces.Length; pieceIndex++)
        {
            var (start, stop, curve) = pieces[pieceIndex];
            if (start != end || !(start < stop && stop <= 1) || curve.ControlPoints.Length > MaximumCapAxisControls)
                throw new ArgumentException("Cap pieces must partition a bounded unit side.");
            var space = new SplineSpace(curve.Degree, curve.Knots);
            if (space.Domain != (0d, 1d))
                throw new ArgumentException("Each cap piece curve must have a clamped unit domain.");
            var row = curve.ControlPoints.ToArray();
            ValidateRow(row, space.ControlCount, nameof(pieces));
            if (previous is { } last &&
                last.Numerator.Divide(last.Weight).Subtract(row[0].Numerator.Divide(row[0].Weight)).Length > CornerPositionTolerance)
                throw new ArgumentException("Consecutive cap pieces must meet in traversal order.");
            var scale = (previous?.Weight ?? 1) / row[0].Weight;
            for (var i = 0; i < row.Length; i++)
                row[i] = new(row[i].Numerator.Scale(scale), row[i].Weight * scale);
            ValidateRow(row, space.ControlCount, nameof(pieces));
            first ??= row[0];
            previous = row[^1];

            if (space.Degree != degree)
            {
                var raised = SplineSpace.Polynomial(degree, 0, 1);
                row = space.Embed(row, raised);
                space = raised;
            }
            var skip = pieceIndex == 0 ? 0 : 1;
            if (points.Count + row.Length - skip > MaximumCapAxisControls)
                throw new ArgumentException("The assembled cap side exceeds the 256-control limit.");
            foreach (var knot in space.Knots[(degree + 1)..space.ControlCount])
                knots.Add(start + (stop - start) * knot);
            knots.AddRange(Enumerable.Repeat(stop, degree + (pieceIndex + 1 == pieces.Length ? 1 : 0)));
            // At a tolerated join the preceding piece owns the shared control.
            points.AddRange(row.Skip(skip));
            end = stop;
        }

        if (end != 1)
            throw new ArgumentException("The cap side must cover its complete unit interval.");
        if (reverse)
        {
            knots.Reverse();
            for (var i = 0; i < knots.Count; i++)
                knots[i] = 1 - knots[i];
            points.Reverse();
        }
        return (new(degree, knots.ToArray()), points.ToArray());
    }

    private static SplineSpace GetCommonSideSpace(SplineSpace first, SplineSpace second)
    {
        var degree = Math.Max(first.Degree, second.Degree);
        var multiplicities = new SortedDictionary<double, int>();
        foreach (var space in new[] { first, second })
        {
            if (space.Degree != degree && space.ControlCount != space.Degree + 1)
                throw new NotSupportedException("Opposite cap sides have incompatible multispan spline degrees.");
            var inner = space.Knots[(space.Degree + 1)..space.ControlCount];
            for (var i = 0; i < inner.Length;)
            {
                var start = i++;
                while (i < inner.Length && inner[i] == inner[start])
                    i++;
                multiplicities[inner[start]] = Math.Max(multiplicities.GetValueOrDefault(inner[start]), i - start);
            }
        }
        if (multiplicities.Values.Sum() + degree + 1 > MaximumCapAxisControls)
            throw new ArgumentException("The compatible cap space exceeds the 256-control limit.");
        return new(degree, [.. Enumerable.Repeat(0d, degree + 1),
            .. multiplicities.SelectMany(pair => Enumerable.Repeat(pair.Key, pair.Value)), .. Enumerable.Repeat(1d, degree + 1)]);
    }

    private static PlanarSurface3d? GetSimplePlanarRim(HomogeneousBSplineSurface tensor, int countU, int countV)
    {
        const double machineEpsilon = 2.2204460492503131e-16;
        if (!PlanarSplineChart.TryCreate(tensor, out var chart))
            return null;
        var plane = chart.Plane;

        Span<Vector2d> corners = stackalloc Vector2d[4];
        var center = default(Vector2d);
        for (var side = 0; side < corners.Length; side++)
        {
            corners[side] = PointOnSide(side, 0);
            center = new(center.X + .25 * corners[side].X, center.Y + .25 * corners[side].Y);
        }
        var scale = 0d;
        foreach (var corner in corners)
            scale = Math.Max(scale, Difference(corner, center).MaximumMagnitude);
        var margin = 128 * machineEpsilon * scale * scale;
        for (var side = 0; side < corners.Length; side++)
        {
            var start = corners[side];
            var end = corners[(side + 1) % 4];
            var a = Difference(start, center);
            var b = Difference(end, center);
            if (!(a.Cross(b) > margin))
                return null;
            var chord = Difference(end, start);
            var previous = start;
            var count = side % 2 == 0 ? countU : countV;
            for (var i = 1; i < count; i++)
            {
                var point = PointOnSide(side, i);
                var radial = Difference(point, center);
                if (!(Difference(point, previous).Dot(chord) > margin) ||
                    (i < count - 1 && !(a.Cross(radial) > margin && radial.Cross(b) > margin)))
                    return null;
                previous = point;
            }
        }
        return plane;

        Vector2d PointOnSide(int side, int i)
        {
            var index = side switch
            {
                0 => i * countV,
                1 => (countU - 1) * countV + i,
                2 => (countU - 1 - i) * countV + countV - 1,
                _ => countV - 1 - i,
            };
            tensor.ControlPoints[index].TryGetCartesianPoint(out var point);
            var offset = point.OffsetFrom(plane.Origin);
            return new(offset.Dot(plane.AxisU), offset.Dot(plane.AxisV));
        }

        static Vector2d Difference(Vector2d a, Vector2d b) => new(a.X - b.X, a.Y - b.Y);
    }
}
