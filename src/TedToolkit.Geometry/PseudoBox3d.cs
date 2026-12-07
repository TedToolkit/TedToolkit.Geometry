// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPseudoBox.h and SmPseudoBox.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>
/// A double-precision box described by three direction vectors and intervals in their
/// basis. The basis may be skewed or left-handed. The default value is empty on the XYZ basis.
/// </summary>
public readonly partial record struct PseudoBox3d
{
    private const double EffectiveZero = 1e-12;
    private const double Undefined = 1.23456e-61;
    private const double LargeParameter = 1e20;
    private static readonly Vector3d UnitX = new(1, 0, 0);
    private static readonly Vector3d UnitY = new(0, 1, 0);
    private static readonly Vector3d UnitZ = new(0, 0, 1);
    private readonly Vector3d _first;
    private readonly Vector3d _second;
    private readonly Vector3d _third;
    private readonly bool _hasCustomBasis;
    private readonly bool _hasNonOrthogonalBasis;

    private PseudoBox3d(Vector3d first, Vector3d second, Vector3d third, Bounds3d intervals, bool orthogonal)
    {
        _hasCustomBasis = first != UnitX || second != UnitY || third != UnitZ;
        _first = _hasCustomBasis ? first : default;
        _second = _hasCustomBasis ? second : default;
        _third = _hasCustomBasis ? third : default;
        _hasNonOrthogonalBasis = !orthogonal;
        Intervals = intervals;
    }

    /// <summary>Creates a box using the world axes and the supplied bounds.</summary>
    public PseudoBox3d(Bounds3d bounds)
    {
        default(PseudoBox3d).TryWithBounds(bounds.Min, bounds.Max, out var result);
        this = result;
    }

    /// <summary>The XYZ basis with all three intervals in their initial state.</summary>
    public static PseudoBox3d Empty => default;

    /// <summary>The interval box in basis coordinates. Its endpoints preserve their supplied order.</summary>
    public Bounds3d Intervals { get; }

    /// <summary>The ordered basis vectors. Vector lengths may differ from one after a raw replacement.</summary>
    public (Vector3d First, Vector3d Second, Vector3d Third) Basis => (First, Second, Third);

    /// <summary>Whether the complete basis was classified as orthogonal at its last assignment.</summary>
    public bool HasOrthogonalBasis => !_hasNonOrthogonalBasis;

    /// <summary>The signed lengths of the three basis intervals.</summary>
    public Vector3d Size => Intervals.Size;

    /// <summary>The largest signed length of a basis interval.</summary>
    public double MaximumLength => Intervals.MaximumLength;

    /// <summary>The signed area spanned by the first two basis intervals.</summary>
    public double BaseArea => Size.X * Size.Y * Math.Sqrt(First.Cross(Second).LengthSquared);

    /// <summary>The signed volume, including the sign of the basis determinant.</summary>
    public double SignedVolume => Size.X * Size.Y * Size.Z * First.Dot(Second.Cross(Third));

    /// <summary>Whether all intervals are in their initial state.</summary>
    public bool IsInitial => Intervals.IsInitial;

    /// <summary>Whether at least one interval has a negative length.</summary>
    public bool HasNegativeVolume => Intervals.HasNegativeVolume;

    /// <summary>Whether all intervals are bounded on both sides.</summary>
    public bool IsBounded => Intervals.IsBounded;

    /// <summary>The boundedness classifications in basis order.</summary>
    public (IntervalBoundaryKind First, IntervalBoundaryKind Second, IntervalBoundaryKind Third) BoundaryKinds =>
        Intervals.BoundaryKinds;

    /// <summary>Whether the intervals and basis avoid the native undefined encodings.</summary>
    public bool IsDefined => Intervals.IsDefined && IsInitialized(First) && IsInitialized(Second) && IsInitialized(Third);

    /// <summary>Whether the three intervals are ordered and the basis vectors are unit length.</summary>
    public bool IsValid => Intervals.IsValid && IsUnitLength(First) && IsUnitLength(Second) && IsUnitLength(Third);

    private Vector3d First => _hasCustomBasis ? _first : UnitX;

    private Vector3d Second => _hasCustomBasis ? _second : UnitY;

    private Vector3d Third => _hasCustomBasis ? _third : UnitZ;

    /// <summary>Creates a box from a nonsingular basis, normalizing the vectors independently.</summary>
    public static bool TryCreate(Vector3d first, Vector3d second, Vector3d third, Bounds3d intervals, out PseudoBox3d box)
    {
        if (!Empty.TryWithBasis(first, second, third, out box))
            return false;

        box = box.WithIntervals(intervals);
        return true;
    }

    /// <summary>Returns a basis vector by its zero-based index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside zero through two.</exception>
    public Vector3d GetBasis(int index) => index switch
    {
        0 => First,
        1 => Second,
        2 => Third,
        _ => throw new ArgumentOutOfRangeException(nameof(index)),
    };

    /// <summary>Returns an encoded interval by its zero-based basis index.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside zero through two.</exception>
    public ParameterInterval GetInterval(int index) => Intervals.GetAxis(index);

    /// <summary>Clears all intervals while retaining the basis.</summary>
    public PseudoBox3d Clear() => WithIntervals(Bounds3d.Empty);

    /// <summary>Uses the world axes while retaining the encoded intervals.</summary>
    public PseudoBox3d WithWorldBasis() => new(UnitX, UnitY, UnitZ, Intervals, orthogonal: true);

    /// <summary>Replaces and normalizes the complete basis, leaving the intervals in place.</summary>
    /// <returns>False if the input determinant is below the native tolerance or nonfinite.</returns>
    public bool TryWithBasis(Vector3d first, Vector3d second, Vector3d third, out PseudoBox3d box)
    {
        var determinant = Determinant(first, second, third);
        if (Math.Abs(determinant) < EffectiveZero || !double.IsFinite(determinant))
        {
            box = this;
            return false;
        }

        first = NormalizeBasis(first);
        second = NormalizeBasis(second);
        third = NormalizeBasis(third);
        var orthogonal = Math.Abs(first.Dot(second)) < EffectiveZero &&
                         Math.Abs(second.Dot(third)) < EffectiveZero &&
                         Math.Abs(third.Dot(first)) < EffectiveZero;
        box = new(first, second, third, Intervals, orthogonal);
        return true;
    }

    /// <summary>
    /// Replaces a nonzero basis vector without normalization or recomputation of the stored orthogonality flag.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside zero through two.</exception>
    public bool TryWithBasisVector(int index, Vector3d vector, out PseudoBox3d box)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(index, 2);
        box = this;
        if (vector.LengthSquared < EffectiveZero * EffectiveZero || !vector.IsFinite)
            return false;

        box = new(index == 0 ? vector : First, index == 1 ? vector : Second, index == 2 ? vector : Third,
            Intervals, HasOrthogonalBasis);
        return true;
    }

    /// <summary>Replaces the three encoded intervals with the supplied basis-space bounds.</summary>
    public PseudoBox3d WithIntervals(Bounds3d intervals) => new(First, Second, Third, intervals, HasOrthogonalBasis);

    /// <summary>Replaces one interval in place in basis order.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside zero through two.</exception>
    public PseudoBox3d WithInterval(int index, ParameterInterval interval) => WithIntervals(index switch
    {
        0 => Intervals.WithX(interval),
        1 => Intervals.WithY(interval),
        2 => Intervals.WithZ(interval),
        _ => throw new ArgumentOutOfRangeException(nameof(index)),
    });

    /// <summary>Replaces all three intervals with ordered endpoint pairs.</summary>
    /// <remarks>On failure, each valid interval is still replaced and each reversed interval is retained.</remarks>
    public bool TryWithBounds(Point3d min, Point3d max, out PseudoBox3d box)
    {
        var firstValid = GetInterval(0).TryWithBounds(min.X, max.X, out var first);
        var secondValid = GetInterval(1).TryWithBounds(min.Y, max.Y, out var second);
        var thirdValid = GetInterval(2).TryWithBounds(min.Z, max.Z, out var third);
        box = WithIntervals(new(first, second, third));
        return firstValid && secondValid && thirdValid;
    }

    /// <summary>Lowers the first interval's minimum, matching the common behavior of the native minimum setters.</summary>
    public bool TryWithFirstMinimum(double value, out PseudoBox3d box)
    {
        var interval = GetInterval(0);
        box = this;
        if (value > interval.Min)
            return false;

        interval.TryWithMinimum(value, out var updated);
        box = WithInterval(0, updated);
        return true;
    }

    /// <summary>Lowers the first interval's maximum, matching the common behavior of the native maximum setters.</summary>
    /// <remarks>A value below the minimum retains the interval and still returns true.</remarks>
    public bool TryWithFirstMaximum(double value, out PseudoBox3d box)
    {
        var interval = GetInterval(0);
        box = this;
        if (value > interval.Max)
            return false;

        interval.TryWithMaximum(value, out var updated);
        box = WithInterval(0, updated);
        return true;
    }

    /// <summary>Replaces all three intervals with the native unbounded encodings without changing the basis.</summary>
    public PseudoBox3d WithUnboundedIntervals() => WithIntervals(Bounds3d.Unbounded);

    /// <summary>Extends the basis intervals to include the specified world point.</summary>
    /// <exception cref="InvalidOperationException">The basis-coordinate mapping cannot be inverted.</exception>
    public PseudoBox3d Include(Point3d point)
    {
        if (!TryInvertAbsolute(point, out var coordinates))
            throw new InvalidOperationException("The box basis cannot be inverted.");
        return WithIntervals(Intervals.Include(coordinates));
    }

    /// <summary>Moves each bounded interval endpoint outward by the supplied distance.</summary>
    public PseudoBox3d Expand(double distance) => WithIntervals(Intervals.Expand(distance));

    /// <summary>Encloses the box swept along the supplied world-space displacement.</summary>
    /// <exception cref="InvalidOperationException">The basis-coordinate mapping cannot be inverted.</exception>
    public PseudoBox3d ExpandSweep(Vector3d displacement)
    {
        if (!TryInvertAbsolute(displacement.AsPoint(), out var local))
            throw new InvalidOperationException("The box basis cannot be inverted.");
        return WithIntervals(new(Sweep(GetInterval(0), local.X), Sweep(GetInterval(1), local.Y), Sweep(GetInterval(2), local.Z)));
    }

    /// <summary>Compares corresponding vectors and interval endpoints using the native tolerances.</summary>
    public bool IsApproximatelyEqualTo(PseudoBox3d other) =>
        HasOrthogonalBasis == other.HasOrthogonalBasis && BasisVectorEquals(First, other.First) &&
        BasisVectorEquals(Second, other.Second) && BasisVectorEquals(Third, other.Third) &&
        Intervals.IsApproximatelyEqualTo(other.Intervals);

    /// <summary>Gets the signed world axis corresponding to each basis vector, using one through three for X through Z.</summary>
    public bool TryGetWorldAxisAlignment(out (int First, int Second, int Third) axes) =>
        TryGetBasisAlignment(Empty, out axes);

    /// <summary>Gets the signed correspondence of this box's basis vectors with the other box's basis.</summary>
    public bool TryGetBasisAlignment(PseudoBox3d other, out (int First, int Second, int Third) axes)
    {
        axes = default;
        if (!HasOrthogonalBasis)
            return false;

        var first = Divide(other.First, Math.Sqrt(other.First.LengthSquared));
        var second = Divide(other.Second, Math.Sqrt(other.Second.LengthSquared));
        var third = Divide(other.Third, Math.Sqrt(other.Third.LengthSquared));
        var a = GetAlignedAxis(First, first, second, third);
        var b = GetAlignedAxis(Second, first, second, third);
        var c = GetAlignedAxis(Third, first, second, third);
        if (a == 0 || b == 0 || c == 0)
            return false;

        axes = (a, b, c);
        return true;
    }

    private static bool IsInitialized(Vector3d basis) => basis.X != Undefined && basis.Y != Undefined && basis.Z != Undefined;

    private static bool IsUnitLength(Vector3d basis) => Math.Abs(Math.Sqrt(basis.LengthSquared) - 1) <= EffectiveZero;

    private static Vector3d Divide(Vector3d vector, double divisor) => new(vector.X / divisor, vector.Y / divisor, vector.Z / divisor);

    private static Vector3d NormalizeBasis(Vector3d basis) =>
        Math.Abs(basis.LengthSquared - 1) <= EffectiveZero ? basis : Divide(basis, Math.Sqrt(basis.LengthSquared));

    private static double Determinant(Vector3d a, Vector3d b, Vector3d c) =>
        a.X * b.Y * c.Z - a.X * b.Z * c.Y + a.Y * b.Z * c.X - a.Y * b.X * c.Z +
        a.Z * b.X * c.Y - a.Z * b.Y * c.X;

    private static int GetAlignedAxis(Vector3d basis, Vector3d first, Vector3d second, Vector3d third)
    {
        var length = Math.Sqrt(basis.LengthSquared);
        var a = basis.Dot(first) / length;
        var b = basis.Dot(second) / length;
        var c = basis.Dot(third) / length;
        return ParameterInterval.Same(a, 1) ? 1 : ParameterInterval.Same(a, -1) ? -1 :
            ParameterInterval.Same(b, 1) ? 2 : ParameterInterval.Same(b, -1) ? -2 :
            ParameterInterval.Same(c, 1) ? 3 : ParameterInterval.Same(c, -1) ? -3 : 0;
    }

    private static bool BasisVectorEquals(Vector3d left, Vector3d right)
    {
        if (!IsInitialized(left) || !IsInitialized(right))
            return IsInitialized(left) == IsInitialized(right);

        var delta = left.Subtract(right);
        var absoluteSum = Math.Abs(delta.X) + Math.Abs(delta.Y) + Math.Abs(delta.Z);
        return absoluteSum < EffectiveZero * (1 + left.AsPoint().MaximumMagnitude);
    }

    private static ParameterInterval Sweep(ParameterInterval interval, double amount)
    {
        interval.TryWithBounds(interval.Min + (amount > 0 ? 0 : amount),
            interval.Max + (amount > 0 ? amount : 0), out var swept);
        return swept;
    }
}
