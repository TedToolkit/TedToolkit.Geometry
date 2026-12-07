// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmTransform and the matrix routines in SmGeomUtility, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>
/// A double-precision affine mapping and its SMLib-compatible homogeneous matrix.
/// The default value is the identity mapping.
/// </summary>
/// <remarks>
/// Homogeneous matrix operations preserve all sixteen coefficients. Point and vector
/// evaluation use the affine three-coordinate rule, including for imported matrices.
/// </remarks>
public readonly partial record struct Transform3d
{
    private const double EffectiveZero = 1e-12;
    private static readonly MatrixRow UnitXRow = new(new Vector3d(1, 0, 0), 0);
    private static readonly MatrixRow UnitYRow = new(new Vector3d(0, 1, 0), 0);
    private static readonly MatrixRow UnitZRow = new(new Vector3d(0, 0, 1), 0);
    private static readonly MatrixRow UnitWRow = new(default, 1);
    private readonly MatrixRow _x;
    private readonly MatrixRow _y;
    private readonly MatrixRow _z;
    private readonly MatrixRow _w;
    private readonly bool _hasStoredRows;

    private Transform3d(MatrixRow x, MatrixRow y, MatrixRow z, MatrixRow w)
    {
        _hasStoredRows = x != UnitXRow || y != UnitYRow || z != UnitZRow || w != UnitWRow;
        _x = _hasStoredRows ? x : default;
        _y = _hasStoredRows ? y : default;
        _z = _hasStoredRows ? z : default;
        _w = _hasStoredRows ? w : default;
    }

    /// <summary>
    /// Creates an affine mapping from a target origin and basis vectors. When Z is omitted,
    /// it is the cross product of the supplied X and Y vectors.
    /// </summary>
    public Transform3d(Point3d origin, Vector3d xAxis, Vector3d yAxis, Vector3d? zAxis = null)
        : this(new MatrixRow(xAxis, 0), new MatrixRow(yAxis, 0),
            new MatrixRow(zAxis ?? xAxis.Cross(yAxis), 0), new MatrixRow(Vector(origin), 1))
    {
    }

    private MatrixRow XRow => _hasStoredRows ? _x : UnitXRow;
    private MatrixRow YRow => _hasStoredRows ? _y : UnitYRow;
    private MatrixRow ZRow => _hasStoredRows ? _z : UnitZRow;
    private MatrixRow WRow => _hasStoredRows ? _w : UnitWRow;

    /// <summary>Gets the identity mapping.</summary>
    public static Transform3d Identity => default;

    /// <summary>Gets the image of the origin.</summary>
    public Point3d Origin => WRow.Vector.AsPoint();

    /// <summary>Gets the image of the unit X vector.</summary>
    public Vector3d XAxis => XRow.Vector;

    /// <summary>Gets the image of the unit Y vector.</summary>
    public Vector3d YAxis => YRow.Vector;

    /// <summary>Gets the image of the unit Z vector.</summary>
    public Vector3d ZAxis => ZRow.Vector;

    /// <summary>Reads a homogeneous matrix in row-major storage with row-vector multiplication.</summary>
    public static Transform3d FromRowVectorMatrix(ReadOnlySpan<double> matrix)
    {
        if (matrix.Length < 16)
            throw new ArgumentException("A homogeneous matrix requires sixteen elements.", nameof(matrix));

        return new Transform3d(ReadRow(matrix), ReadRow(matrix[4..]), ReadRow(matrix[8..]), ReadRow(matrix[12..]));
    }

    /// <summary>Reads a homogeneous matrix in row-major storage with column-vector multiplication.</summary>
    public static Transform3d FromColumnVectorMatrix(ReadOnlySpan<double> matrix) =>
        FromRowVectorMatrix(matrix).Transpose();

    /// <summary>Writes the homogeneous coefficients in row-major order for row vectors.</summary>
    public void CopyRowVectorMatrixTo(Span<double> destination)
    {
        if (destination.Length < 16)
            throw new ArgumentException("A homogeneous matrix requires sixteen elements.", nameof(destination));

        WriteRow(destination, XRow);
        WriteRow(destination[4..], YRow);
        WriteRow(destination[8..], ZRow);
        WriteRow(destination[12..], WRow);
    }

    /// <summary>Writes the equivalent column-vector homogeneous matrix in row-major order.</summary>
    public void CopyColumnVectorMatrixTo(Span<double> destination) => Transpose().CopyRowVectorMatrixTo(destination);

    /// <summary>Returns a matrix with rows and columns exchanged.</summary>
    public Transform3d Transpose()
    {
        var x = XRow;
        var y = YRow;
        var z = ZRow;
        var w = WRow;
        return new Transform3d(
            new MatrixRow(new Vector3d(x.Vector.X, y.Vector.X, z.Vector.X), w.Vector.X),
            new MatrixRow(new Vector3d(x.Vector.Y, y.Vector.Y, z.Vector.Y), w.Vector.Y),
            new MatrixRow(new Vector3d(x.Vector.Z, y.Vector.Z, z.Vector.Z), w.Vector.Z),
            new MatrixRow(new Vector3d(x.W, y.W, z.W), w.W));
    }

    /// <summary>Copies a right-handed coordinate frame into a transform.</summary>
    public static Transform3d FromFrame(Frame3d frame) => new(frame.Origin, frame.XAxis, frame.YAxis, frame.ZAxis);

    /// <summary>
    /// Creates the native mapping between two bases. When the source is singular, composes
    /// the unchanged source with the target, matching the native constructor.
    /// </summary>
    public static Transform3d CreateAlignment(Transform3d source, Transform3d target) =>
        (source.TryInvert(out var inverse) ? inverse : source).Then(target);

    /// <summary>Maps a point through the linear part and translation.</summary>
    public Point3d Transform(Point3d point) =>
        WRow.Vector.Add(XAxis.Scale(point.X)).Add(YAxis.Scale(point.Y)).Add(ZAxis.Scale(point.Z)).AsPoint();

    /// <summary>Maps a vector through the linear part.</summary>
    public Vector3d Transform(Vector3d vector) =>
        XAxis.Scale(vector.X).Add(YAxis.Scale(vector.Y)).Add(ZAxis.Scale(vector.Z));

    internal bool TryGetSimilarityScale(out double scale)
    {
        const double tolerance = 1e-12;
        scale = XAxis.Length;
        if (!(scale > 0 && double.IsFinite(scale)) ||
            !(Math.Abs(YAxis.Length / scale - 1) <= tolerance) ||
            !(Math.Abs(ZAxis.Length / scale - 1) <= tolerance))
            return false;
        var x = XAxis.Divide(scale);
        var y = YAxis.Divide(scale);
        var z = ZAxis.Divide(scale);
        return Math.Abs(x.Dot(y)) <= tolerance && Math.Abs(x.Dot(z)) <= tolerance && Math.Abs(y.Dot(z)) <= tolerance;
    }

    /// <summary>Maps a point back through the inverse affine mapping.</summary>
    public bool TryInverseTransform(Point3d point, out Point3d result)
    {
        var invertible = TryInverseTransform(Vector(point).Subtract(WRow.Vector), out var vector);
        result = vector.AsPoint();
        return invertible;
    }

    /// <summary>Maps a vector back through the inverse linear part.</summary>
    public bool TryInverseTransform(Vector3d vector, out Vector3d result)
    {
        var x = YAxis.Cross(ZAxis);
        var y = ZAxis.Cross(XAxis);
        var z = XAxis.Cross(YAxis);
        var determinant = XAxis.Dot(x);
        if (IsZero(determinant) || !double.IsFinite(determinant))
        {
            result = default;
            return false;
        }

        result = new Vector3d(vector.Dot(x) / determinant, vector.Dot(y) / determinant, vector.Dot(z) / determinant);
        return true;
    }

    /// <summary>Applies this mapping and then the supplied mapping.</summary>
    public Transform3d Then(Transform3d next) =>
        new(next.MultiplyRow(XRow), next.MultiplyRow(YRow), next.MultiplyRow(ZRow), next.MultiplyRow(WRow));

    /// <summary>Replaces the target origin while preserving the other coefficients.</summary>
    public Transform3d WithOrigin(Point3d origin) => new(XRow, YRow, ZRow, new MatrixRow(Vector(origin), WRow.W));

    /// <summary>Replaces the target X vector while preserving the other coefficients.</summary>
    public Transform3d WithXAxis(Vector3d axis) => new(new MatrixRow(axis, XRow.W), YRow, ZRow, WRow);

    /// <summary>Replaces the target Y vector while preserving the other coefficients.</summary>
    public Transform3d WithYAxis(Vector3d axis) => new(XRow, new MatrixRow(axis, YRow.W), ZRow, WRow);

    /// <summary>Replaces the target Z vector while preserving the other coefficients.</summary>
    public Transform3d WithZAxis(Vector3d axis) => new(XRow, YRow, new MatrixRow(axis, ZRow.W), WRow);

    /// <summary>Sets the homogeneous extension to the affine values zero, zero, zero, one.</summary>
    public Transform3d WithAffineExtension() => new(Origin, XAxis, YAxis, ZAxis);

    internal static ScaledNumber MaximumStretchBound(ScaledVector3d x, ScaledVector3d y, ScaledVector3d z)
    {
        // The maximum absolute row sum of the Gram matrix bounds its largest eigenvalue.
        var xy = Abs(x.Dot(y));
        var xz = Abs(x.Dot(z));
        var yz = Abs(y.Dot(z));
        var rowX = x.Dot(x).Add(xy).Add(xz);
        var rowY = y.Dot(y).Add(xy).Add(yz);
        var rowZ = z.Dot(z).Add(xz).Add(yz);
        var maximum = rowX.MagnitudeWithin(rowY) ? rowY : rowX;
        return (maximum.MagnitudeWithin(rowZ) ? rowZ : maximum).SquareRoot();

        static ScaledNumber Abs(ScaledNumber n) => n with { Significand = Math.Abs(n.Significand) };
    }

    internal static double ScaleTolerance(double tolerance, ScaledNumber stretch)
    {
        if (tolerance == 0 || stretch.IsZero)
            return 0;
        var scaled = ScaledNumber.From(tolerance).Multiply(stretch).ToDouble();
        return double.IsFinite(scaled) ? Math.Max(double.Epsilon, scaled)
            : throw new ArithmeticException("A transformed topology tolerance exceeds the finite range.");
    }

    /// <summary>Adds a displacement in target space.</summary>
    public Transform3d Translate(Vector3d offset) => WithOrigin(WRow.Vector.Add(offset).AsPoint());

    /// <summary>
    /// Scales the three target components of the stored basis. If an input center is
    /// supplied, subtracts that center mapped through the scaled basis from the translation.
    /// </summary>
    public Transform3d Scale(Vector3d factors, Point3d? center = null)
    {
        var scaled = WithXAxis(ScaleComponents(XAxis, factors))
            .WithYAxis(ScaleComponents(YAxis, factors))
            .WithZAxis(ScaleComponents(ZAxis, factors));
        return center is { } point ? scaled.Translate(scaled.Transform(Vector(point)).Scale(-1.0)) : scaled;
    }

    /// <summary>Appends the given frame and then the optional native basis scaling.</summary>
    public Transform3d TransformBy(Frame3d frame, Vector3d? factors = null)
    {
        var result = Then(FromFrame(frame));
        return factors is { } scale ? result.Scale(scale) : result;
    }

    /// <summary>Appends a right-handed rotation in radians about a world axis through zero.</summary>
    public Transform3d Rotate(Vector3d axis, double radians) => Then(CreateRotation(default, axis, radians));

    /// <summary>Appends a right-handed rotation in radians about a world axis through the given point.</summary>
    public Transform3d Rotate(Point3d center, Vector3d axis, double radians) => Then(CreateRotation(center, axis, radians));

    /// <summary>Appends reflection in the specified plane. A degenerate normal returns failure.</summary>
    public bool TryReflect(Point3d planePoint, Vector3d normal, out Transform3d result) =>
        TryMapPlane(planePoint, normal, 2.0, out result);

    /// <summary>Appends orthogonal projection to the specified plane. A degenerate normal returns failure.</summary>
    public bool TryProjectOntoPlane(Point3d planePoint, Vector3d normal, out Transform3d result) =>
        TryMapPlane(planePoint, normal, 1.0, out result);

    /// <summary>Composes global X, Y and Z rotations in order, followed by the origin displacement.</summary>
    public static Transform3d FromEulerAngles(double xRadians, double yRadians, double zRadians, Point3d origin = default) =>
        Identity.Rotate(UnitXRow.Vector, xRadians)
            .Rotate(UnitYRow.Vector, yRadians)
            .Rotate(UnitZRow.Vector, zRadians)
            .Translate(Vector(origin));

    /// <summary>Returns the equivalent coordinate frame when the native unit-orthonormal predicate succeeds.</summary>
    public bool TryGetFrame(out Frame3d frame)
    {
        frame = Frame3d.Identity;
        return IsUnitOrthonormal() && Frame3d.TryCreate(Origin, XAxis, YAxis, out frame);
    }

    /// <summary>Returns X, Y and Z rotation angles when the native unit-orthonormal predicate succeeds.</summary>
    public bool TryGetEulerAngles(out (double X, double Y, double Z) angles)
    {
        var orthonormal = IsUnitOrthonormal();
        angles = orthonormal ? Frame3d.DecomposeEulerAngles(XAxis, YAxis, ZAxis) : default;
        return orthonormal;
    }

    /// <summary>Checks SMLib's unit-frame criterion using the determinant and lengths of X and Y.</summary>
    public bool IsUnitOrthonormal() => IsZero(Determinant() - 1.0)
        && IsZero(XAxis.LengthSquared - 1.0) && IsZero(YAxis.LengthSquared - 1.0);

    /// <summary>Checks whether the three nonzero basis vectors are pairwise orthogonal.</summary>
    public bool IsOrthogonal() =>
        AreOrthogonal(XAxis, YAxis) && AreOrthogonal(YAxis, ZAxis) && AreOrthogonal(ZAxis, XAxis);

    /// <summary>
    /// Gets the signed world axis indices of the three basis vectors. A sign identifies
    /// direction and an absolute index of one, two or three identifies X, Y or Z.
    /// </summary>
    public bool TryGetAxisAlignment(out (int X, int Y, int Z) axes)
    {
        axes = default;
        if (!IsOrthogonal())
            return false;

        var x = AlignedAxis(XAxis);
        var y = AlignedAxis(YAxis);
        var z = AlignedAxis(ZAxis);
        if (x == 0 || y == 0 || z == 0)
            return false;

        axes = (x, y, z);
        return true;
    }

    /// <summary>Compares the homogeneous coefficients within SMLib's absolute equality tolerance.</summary>
    public bool IsApproximatelyEqualTo(Transform3d other) =>
        RowsEqual(XRow, other.XRow) && RowsEqual(YRow, other.YRow)
        && RowsEqual(ZRow, other.ZRow) && RowsEqual(WRow, other.WRow);

    /// <summary>
    /// Evaluates the point and its mixed partial derivatives through order five.
    /// The position is at index zero. In the cube of side order plus one, W varies
    /// fastest followed by V and U. Higher-order derivatives are zero.
    /// </summary>
    public void Evaluate(Point3d point, int order, Span<Vector3d> samples)
    {
        if ((uint)order > 5)
            throw new ArgumentOutOfRangeException(nameof(order));
        var side = order + 1;
        var count = side * side * side;
        if (samples.Length < count)
            throw new ArgumentException("The result span must hold the derivative cube.", nameof(samples));

        samples[0] = Vector(Transform(point));
        samples[1..count].Clear();
        if (order != 0)
        {
            samples[1] = ZAxis;
            samples[side] = YAxis;
            samples[side * side] = XAxis;
        }
    }

    private MatrixRow MultiplyRow(MatrixRow row) =>
        XRow.Scale(row.Vector.X).Add(YRow.Scale(row.Vector.Y))
            .Add(ZRow.Scale(row.Vector.Z)).Add(WRow.Scale(row.W));

    private static Transform3d CreateRotation(Point3d center, Vector3d axis, double radians)
    {
        if (!double.IsFinite(radians))
            throw new ArgumentOutOfRangeException(nameof(radians));
        if (!axis.TryUnitize(out var unit))
            unit = UnitXRow.Vector;
        return CreateRotationFromUnit(center, unit, radians);
    }

    private static Transform3d CreateRotationFromUnit(Point3d center, Vector3d unit, double radians)
    {
        var (sine, cosine) = Math.SinCos(radians);
        var t = 1.0 - cosine;
        var (u, v, w) = unit;
        var u2 = u * u;
        var v2 = v * v;
        var w2 = w * w;
        var (a, b, c) = center;
        return new Transform3d(
            new Point3d(
                (a * (v2 + w2) - u * (b * v + c * w)) * t + (b * w - c * v) * sine,
                (b * (u2 + w2) - v * (a * u + c * w)) * t + (c * u - a * w) * sine,
                (c * (u2 + v2) - w * (a * u + b * v)) * t + (a * v - b * u) * sine),
            new Vector3d(u2 + (v2 + w2) * cosine, u * v * t + w * sine, u * w * t - v * sine),
            new Vector3d(u * v * t - w * sine, v2 + (u2 + w2) * cosine, v * w * t + u * sine),
            new Vector3d(u * w * t + v * sine, v * w * t - u * sine, w2 + (u2 + v2) * cosine));
    }

    private bool TryMapPlane(Point3d point, Vector3d normal, double multiplier, out Transform3d result)
    {
        if (!normal.TryUnitize(out var unit))
        {
            result = this;
            return false;
        }

        var offset = multiplier * Vector(point).Dot(unit);
        result = Then(new Transform3d(unit.Scale(offset).AsPoint(),
            UnitXRow.Vector.Subtract(unit.Scale(multiplier * unit.X)),
            UnitYRow.Vector.Subtract(unit.Scale(multiplier * unit.Y)),
            UnitZRow.Vector.Subtract(unit.Scale(multiplier * unit.Z))));
        return true;
    }

    private static Vector3d ScaleComponents(Vector3d vector, Vector3d scale) =>
        new(vector.X * scale.X, vector.Y * scale.Y, vector.Z * scale.Z);

    private static bool AreOrthogonal(Vector3d first, Vector3d second) =>
        IsZero(first.Dot(second) / Math.Sqrt(first.LengthSquared) / Math.Sqrt(second.LengthSquared));

    private static int AlignedAxis(Vector3d axis)
    {
        var length = Math.Sqrt(axis.LengthSquared);
        var x = axis.X / length;
        var y = axis.Y / length;
        var z = axis.Z / length;
        if (NearUnit(x))
            return x < 0 ? -1 : 1;
        if (NearUnit(y))
            return y < 0 ? -2 : 2;
        if (NearUnit(z))
            return z < 0 ? -3 : 3;
        return 0;
    }

    private static bool NearUnit(double value) =>
        Math.Abs(Math.Abs(value) - 1.0) <= EffectiveZero * (1.0 + Math.Max(Math.Abs(value), 1.0));

    private static bool RowsEqual(MatrixRow left, MatrixRow right)
    {
        var difference = left.Vector.Subtract(right.Vector);
        return IsZero(difference.X) && IsZero(difference.Y) && IsZero(difference.Z) && IsZero(left.W - right.W);
    }

    private static bool IsZero(double value) => Math.Abs(value) <= EffectiveZero;

    private static Vector3d Vector(Point3d point) => new(point.X, point.Y, point.Z);

    private static MatrixRow ReadRow(ReadOnlySpan<double> row) => new(new Vector3d(row[0], row[1], row[2]), row[3]);

    private static void WriteRow(Span<double> destination, MatrixRow row)
    {
        destination[0] = row.Vector.X;
        destination[1] = row.Vector.Y;
        destination[2] = row.Vector.Z;
        destination[3] = row.W;
    }

    private readonly record struct MatrixRow(Vector3d Vector, double W)
    {
        public MatrixRow Scale(double scale) => new(Vector.Scale(scale), W * scale);
        public MatrixRow Add(MatrixRow other) => new(Vector.Add(other.Vector), W + other.W);
    }
}
