// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts control-polygon extent, subdivision, normal cones and pair tests from ssi/src/piece.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies a pair of positive-weight Bézier surface cells before tracing.</summary>
public enum SplineIntersectionCellRelation
{
    /// <summary>The tests leave the pair unresolved.</summary>
    Unresolved,
    /// <summary>A control-hull slab separates the two cells by more than the padding.</summary>
    Separated,
    /// <summary>The cones of regular normals are disjoint, including opposite normals.</summary>
    Transverse,
}

public readonly partial record struct SplineIntersectionBezierPiece
{
    private readonly BSplineSurface? _proofSurface;
    private readonly SplineIntersectionControlProof? _controlProof;

    internal SplineIntersectionBezierPiece(BSplineSurface surface, bool continuesAfterU, bool continuesAfterV,
        SplineIntersectionControlProof? controlProof) : this(surface, continuesAfterU, continuesAfterV)
    {
        _proofSurface = surface;
        _controlProof = controlProof;
    }

    // A public with-expression may replace the positional Surface, invalidating the old enclosure.
    internal SplineIntersectionControlProof? ControlProof => ReferenceEquals(Surface, _proofSurface) ? _controlProof : null;

    internal Bounds3d ReadIntersectionHull() => ControlProof?.Hull ?? ReadBezierCell().GetControlNetBounds();

    /// <inheritdoc />
    public bool Equals(SplineIntersectionBezierPiece other) =>
        EqualityComparer<BSplineSurface>.Default.Equals(Surface, other.Surface) &&
        ContinuesAfterU == other.ContinuesAfterU && ContinuesAfterV == other.ContinuesAfterV;

    /// <inheritdoc />
    public override int GetHashCode() => HashCode.Combine(Surface, ContinuesAfterU, ContinuesAfterV);

    /// <summary>Gets the longest control polygon along a parameter axis.</summary>
    /// <param name="axis">The direction along a row of control points.</param>
    /// <returns>The longest sum of lengths of consecutive edges in that direction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    public double GetControlPolygonLength(SurfaceParameterAxis axis)
    {
        var alongU = IsU(axis);
        var cell = ReadBezierCell();
        var points = cell.ControlPoints;
        var height = cell.ControlPointCountV;
        var lines = alongU ? height : cell.ControlPointCountU;
        var step = alongU ? height : 1;
        var count = alongU ? cell.ControlPointCountU : height;
        var longest = 0d;
        for (var i = 0; i < lines; i++)
        {
            var start = alongU ? i : i * height;
            var length = 0d;
            for (var j = 0; j + 1 < count; j++, start += step)
                length += points[start + step].OffsetFrom(points[start]).Length;
            longest = Math.Max(longest, length);
        }
        return longest;
    }

    /// <summary>Subdivides the Bézier cell at the midpoint of one parameter interval.</summary>
    /// <param name="axis">The split direction.</param>
    /// <returns>Lower and upper cells in the original UV chart. The lower cell continues into the upper one.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    /// <exception cref="ArithmeticException">A representable interior midpoint cannot be produced.</exception>
    public (SplineIntersectionBezierPiece Lower, SplineIntersectionBezierPiece Upper) Split(SurfaceParameterAxis axis)
    {
        var alongU = IsU(axis);
        var cell = ReadBezierCell();
        var range = alongU ? cell.ActiveSurfaceBounds.U : cell.ActiveSurfaceBounds.V;
        var mid = double.Lerp(range.Min, range.Max, .5);
        if (!(range.Min < mid && mid < range.Max))
            throw new ArithmeticException("The cell has no representable interior midpoint.");
        var (lower, upper) = alongU ? cell.SplitU(mid) : cell.SplitV(mid);
        var source = cell.ActiveSurfaceBounds;
        var proof = ControlProof ?? cell.ReadIntersectionControlProof(source);
        return (new(lower, alongU || ContinuesAfterU, !alongU || ContinuesAfterV,
                proof.Restrict(source, lower.ActiveSurfaceBounds)),
            new(upper, ContinuesAfterU, ContinuesAfterV, proof.Restrict(source, upper.ActiveSurfaceBounds)));
    }

    /// <summary>Estimates an enclosing cone for the cell's regular normal directions from its derivative controls.</summary>
    /// <param name="cone">The direction and half-angle of the cone on success.</param>
    /// <returns>True if the normal directions fit in an open hemisphere at the working precision.</returns>
    /// <remarks>Collapsed or numerically unresolved directions may prevent establishing a cone.</remarks>
    /// <exception cref="InvalidOperationException">The piece does not hold a clamped Bézier cell.</exception>
    public bool TryGetControlNormalCone(out SurfaceNormalCone3d cone)
    {
        if (!TryReadCone(ReadBezierCell(), out cone))
            return false;
        return ControlProof is not { } proof || proof.TryGetNormalCone(cone.Axis, out cone);
    }

    /// <summary>Checks for separation or transverse normals between two Bézier cells.</summary>
    /// <param name="other">The other cell.</param>
    /// <param name="padding">The finite nonnegative model-space gap required to report separation.</param>
    /// <returns>Separation, transverse normals, or an unresolved pair.</returns>
    /// <remarks>The transverse test uses the normal cones and says nothing about whether the cells actually meet.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The padding is invalid.</exception>
    /// <exception cref="InvalidOperationException">Either piece does not hold a clamped Bézier cell.</exception>
    public SplineIntersectionCellRelation ClassifyIntersectionWith(SplineIntersectionBezierPiece other, double padding = 0)
    {
        if (!(padding >= 0 && double.IsFinite(padding)))
            throw new ArgumentOutOfRangeException(nameof(padding));
        var a = ReadBezierCell();
        var b = other.ReadBezierCell();
        var proofA = ControlProof;
        var proofB = other.ControlProof;
        var boxA = ReadIntersectionHull();
        var boxB = other.ReadIntersectionHull();
        for (var i = 0; i < 3; i++)
            if (Apart(boxA.GetAxis(i), boxB.GetAxis(i), padding))
                return SplineIntersectionCellRelation.Separated;
        var hasA = TryGetControlNormalCone(out var first);
        var hasB = other.TryGetControlNormalCone(out var second);
        var origin = a.ControlPoints[0];
        if (hasA && Separates(first.Axis) || hasB && Separates(second.Axis))
            return SplineIntersectionCellRelation.Separated;
        if (hasA && hasB)
        {
            var angle = first.Axis.AngleTo(second.Axis);
            var spread = first.HalfAngle + second.HalfAngle + 1e-9;
            if (spread < angle && angle < Math.PI - spread)
                return SplineIntersectionCellRelation.Transverse;
        }
        return SplineIntersectionCellRelation.Unresolved;

        bool Separates(Vector3d axis)
        {
            var rangeA = proofA is not null ? proofA.Project(origin, axis) : Project(a.ControlPoints, origin, axis);
            var rangeB = proofB is not null ? proofB.Project(origin, axis) : Project(b.ControlPoints, origin, axis);
            return rangeA.HasValue && rangeB.HasValue && Apart(rangeA.Value, rangeB.Value, padding);
        }
    }

    private static bool TryReadCone(BSplineSurface surface, out SurfaceNormalCone3d cone)
    {
        cone = default;
        var points = surface.ControlPoints;
        var origin = points[0];
        var scale = surface.GetControlNetBounds().MaximumLength;
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var w = surface.Weights;
        var rational = !w.IsEmpty && w.ContainsAnyExcept(w[0]);
        var u = surface.DegreeU;
        var v = surface.DegreeV;
        var degreeLimit = BernsteinSurfacePolynomial.MaximumDegree / (rational ? 2 : 1);
        if (u > degreeLimit || v > degreeLimit)
            return false;
        var maximumWeight = 1d;
        if (rational)
        {
            maximumWeight = w[0];
            foreach (var weight in w)
                maximumWeight = Math.Max(maximumWeight, weight);
        }

        var x = new double[points.Length];
        var y = new double[points.Length];
        var z = new double[points.Length];
        var weights = rational ? new double[points.Length] : [];
        for (var i = 0; i < points.Length; i++)
        {
            var weight = rational ? w[i] / maximumWeight : 1;
            if (weight == 0)
                return false;
            var p = points[i].OffsetFrom(origin).Divide(scale).Scale(weight);
            (x[i], y[i], z[i]) = (p.X, p.Y, p.Z);
            if (rational)
                weights[i] = weight;
        }
        var net = new BernsteinSurfaceVector(new(u, v, x.AsSpan()), new(u, v, y.AsSpan()), new(u, v, z.AsSpan()));
        var weightNet = rational ? new BernsteinSurfacePolynomial(u, v, weights.AsSpan()) : null;
        var tangentU = Derivative(SurfaceParameterAxis.U);
        var tangentV = Derivative(SurfaceParameterAxis.V);

        var maxSquared = 0d;
        foreach (var a in tangentU)
        foreach (var b in tangentV)
            maxSquared = Math.Max(maxSquared, a.Cross(b).LengthSquared);
        var tiny = maxSquared * 1e-24;
        var sum = default(Vector3d);
        var count = 0;
        foreach (var a in tangentU)
        foreach (var b in tangentV)
        {
            var normal = a.Cross(b);
            var squared = normal.LengthSquared;
            if (!(squared > tiny))
                continue;
            sum = sum.Add(normal.Divide(Math.Sqrt(squared)));
            count++;
        }
        if (!sum.TryGetLengthAndDirection(out var length, out var direction) || length <= 1e-12 * count)
            return false;

        var least = 1d;
        foreach (var a in tangentU)
        foreach (var b in tangentV)
        {
            var normal = a.Cross(b);
            var squared = normal.LengthSquared;
            if (squared > tiny)
                least = Math.Min(least, normal.Dot(direction) / Math.Sqrt(squared));
        }
        if (!(least > 1e-9))
            return false;
        cone = new(direction, Math.Acos(Math.Clamp(least, -1, 1)));
        return true;

        Vector3d[] Derivative(SurfaceParameterAxis axis)
        {
            var diff = net.Differentiate(axis);
            if (weightNet is not null)
                diff = diff.Multiply(weightNet).Subtract(net.Multiply(weightNet.Differentiate(axis)));
            var vectors = new Vector3d[diff.X.Coefficients.Length];
            var max = Math.Max(diff.X.MaximumAbsoluteCoefficient, Math.Max(diff.Y.MaximumAbsoluteCoefficient, diff.Z.MaximumAbsoluteCoefficient));
            if (max == 0)
                return vectors;
            for (var i = 0; i < vectors.Length; i++)
                vectors[i] = new Vector3d(diff.X.Coefficients[i], diff.Y.Coefficients[i], diff.Z.Coefficients[i]).Divide(max);
            return vectors;
        }
    }

    internal BSplineSurface ReadBezierCell()
    {
        if (Surface is not { } cell || !IsClampedBezierCell(cell))
            throw new InvalidOperationException("The operation requires a single clamped Bézier cell.");
        return cell;
    }

    internal static bool IsClampedBezierCell(BSplineSurface cell)
    {
        return IsClamped(cell.KnotsU, cell.DegreeU) && IsClamped(cell.KnotsV, cell.DegreeV);

        static bool IsClamped(ReadOnlySpan<double> knots, int degree) =>
            knots.Length == 2 * (degree + 1) && knots[0] == knots[degree] &&
            knots[^1] == knots[degree + 1] && knots[0] < knots[^1];
    }

    private static bool IsU(SurfaceParameterAxis axis) => axis switch
    {
        SurfaceParameterAxis.U => true,
        SurfaceParameterAxis.V => false,
        _ => throw new ArgumentOutOfRangeException(nameof(axis)),
    };

    private static bool Apart(ParameterInterval a, ParameterInterval b, double padding) =>
        a.Max + padding < b.Min || b.Max + padding < a.Min;

    private static ParameterInterval? Project(ReadOnlySpan<Point3d> points, Point3d origin, Vector3d axis)
    {
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var point in points)
        {
            var d = point.OffsetFrom(origin);
            var projection = d.Dot(axis);
            var roundoff = 8 * (Math.BitIncrement(1d) - 1) * d.MaximumMagnitude;
            if (!double.IsFinite(projection))
                return null;
            min = Math.Min(min, Math.BitDecrement(projection - roundoff));
            max = Math.Max(max, Math.BitIncrement(projection + roundoff));
        }
        return new(min, max);
    }
}
