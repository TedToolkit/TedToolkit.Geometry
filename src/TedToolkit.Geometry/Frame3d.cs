// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmAxis2Placement and SmVector3d::MakeUnitOrthoVectors in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Failed conditions on the two stored axes of a placement frame.</summary>
[Flags]
public enum FrameAxisIssues
{
    /// <summary>The axes are orthogonal and unit length.</summary>
    None = 0,
    /// <summary>The two axes are not orthogonal.</summary>
    NonOrthogonal = 1,
    /// <summary>The X axis differs from unit length.</summary>
    NonUnitX = 2,
    /// <summary>The Y axis differs from unit length.</summary>
    NonUnitY = 4,
}

/// <summary>
/// A double-precision right-handed coordinate frame.
/// The default value is the world frame.
/// </summary>
public readonly record struct Frame3d
{
    private const double EffectiveZero = 1e-12;
    private static readonly Vector3d UnitX = new(1, 0, 0);
    private static readonly Vector3d UnitY = new(0, 1, 0);
    private static readonly Vector3d UnitZ = new(0, 0, 1);
    private readonly Vector3d _xAxis;
    private readonly Vector3d _yAxis;
    private readonly bool _hasCustomAxes;

    private Frame3d(Point3d origin, Vector3d xAxis, Vector3d yAxis)
    {
        Origin = origin;
        _hasCustomAxes = xAxis != UnitX || yAxis != UnitY;
        _xAxis = _hasCustomAxes ? xAxis : default;
        _yAxis = _hasCustomAxes ? yAxis : default;
    }

    /// <summary>Gets the frame whose origin and axes are the world origin and axes.</summary>
    public static Frame3d Identity => default;

    /// <summary>Gets the frame origin in world coordinates.</summary>
    public Point3d Origin { get; }

    /// <summary>Gets the X axis in world coordinates.</summary>
    public Vector3d XAxis => _hasCustomAxes ? _xAxis : UnitX;

    /// <summary>Gets the Y axis in world coordinates.</summary>
    public Vector3d YAxis => _hasCustomAxes ? _yAxis : UnitY;

    /// <summary>Gets the unit cross product of the X and Y axes.</summary>
    public Vector3d ZAxis
    {
        get
        {
            XAxis.Cross(YAxis).TryUnitize(out var zAxis);
            return zAxis;
        }
    }

    /// <summary>Checks the axes as stored, allowing less than 10⁻¹² in the dot products.</summary>
    public FrameAxisIssues CheckAxes() => CheckAxes(XAxis, YAxis);

    /// <summary>Checks two proposed frame axes before normalization or orthogonalization.</summary>
    /// <param name="xAxis">The proposed X direction.</param>
    /// <param name="yAxis">The proposed Y direction.</param>
    /// <returns>The applicable orthogonality and squared unit-length findings.</returns>
    // Matches placement_assert_valid in SolidCore surface/surface/assert_valid.rs.
    public static FrameAxisIssues CheckAxes(Vector3d xAxis, Vector3d yAxis)
    {
        var issues = FrameAxisIssues.None;
        if (!(Math.Abs(xAxis.Dot(yAxis)) < EffectiveZero))
            issues |= FrameAxisIssues.NonOrthogonal;
        if (!(Math.Abs(xAxis.LengthSquared - 1) < EffectiveZero))
            issues |= FrameAxisIssues.NonUnitX;
        if (!(Math.Abs(yAxis.LengthSquared - 1) < EffectiveZero))
            issues |= FrameAxisIssues.NonUnitY;
        return issues;
    }

    /// <summary>
    /// Creates a frame from X and Y directions, normalizing and orthogonalizing them.
    /// Parallel nonzero directions use the SMLib fallback orientation.
    /// </summary>
    public static bool TryCreate(Point3d origin, Vector3d xDirection, Vector3d yDirection, out Frame3d frame)
    {
        frame = default;
        if (!origin.IsFinite || !xDirection.IsFinite || !yDirection.IsFinite
            || !NormalizeAxis(xDirection, out var xAxis) || !NormalizeAxis(yDirection, out var yAxis))
            return false;

        if (Math.Abs(xAxis.Dot(yAxis)) > EffectiveZero
            && !TryCreateAxes(xDirection, yDirection, out xAxis, out yAxis, out _))
            return false;

        frame = new Frame3d(origin, xAxis, yAxis);
        return true;
    }

    internal static bool TryReadOrthonormalAxes(Point3d origin, Vector3d xAxis, Vector3d yAxis, out Frame3d frame)
    {
        const double tolerance = 1e-8;
        frame = default;
        if (!(origin.IsFinite && Math.Abs(xAxis.Length - 1) <= tolerance &&
              Math.Abs(yAxis.Length - 1) <= tolerance && Math.Abs(xAxis.Dot(yAxis)) <= tolerance))
            return false;

        frame = new(origin, xAxis, yAxis);
        return true;
    }

    /// <summary>Constructs an orthonormal frame from a primary direction and a Y reference.</summary>
    /// <param name="origin">The frame origin.</param>
    /// <param name="xDirection">The nonzero direction of X.</param>
    /// <param name="yReference">A finite vector toward Y. A parallel or zero reference uses the world Y, then world Z fallback.</param>
    /// <param name="frame">The resulting frame on success.</param>
    /// <returns>True when the data defines a finite pair of unit axes.</returns>
    public static bool TryCreateOrthonormal(Point3d origin, Vector3d xDirection, Vector3d yReference, out Frame3d frame)
    {
        // SolidCore math.rs::Transform::orthonormal_frame accepts a zero Y reference.
        frame = default;
        if (!origin.IsFinite || !yReference.IsFinite || !TryCreateAxes(xDirection, yReference, out var x, out var y, out _))
            return false;
        frame = new(origin, x, y);
        return true;
    }

    /// <summary>Creates a STEP-style frame from a Z direction and an X reference direction.</summary>
    public static bool TryCreateFromStep(
        Point3d origin, Vector3d zDirection, Vector3d xReferenceDirection, out Frame3d frame)
    {
        frame = default;
        if (!origin.IsFinite || !xReferenceDirection.IsFinite
            || !TryCreateAxes(zDirection, xReferenceDirection, out _, out var xAxis, out var yAxis))
            return false;

        frame = new Frame3d(origin, xAxis, yAxis);
        return true;
    }

    /// <summary>Creates a frame on the plane whose equation is the dot product with the normal plus the offset equals zero.</summary>
    /// <exception cref="ArgumentException">The normal is too small or the plane data is nonfinite.</exception>
    public static Frame3d FromPlane(Vector3d normal, double offset)
    {
        if (!double.IsFinite(offset) || !TryCreateAxes(normal, null, out _, out var xAxis, out var yAxis))
            throw new ArgumentException("A plane requires a finite nonzero normal and a finite offset.");

        var length = Math.Sqrt(normal.LengthSquared);
        return new Frame3d(normal.Scale(-offset / length / length).AsPoint(), xAxis, yAxis);
    }

    /// <summary>Maps the source frame onto the target frame, using world coordinates for both.</summary>
    public static Frame3d CreateAlignment(Frame3d source, Frame3d target) => source.Inverse().Then(target);

    /// <summary>Converts a local point to world coordinates.</summary>
    public Point3d ToWorld(Point3d point) => Vector(Origin).Add(ToWorld(Vector(point))).AsPoint();

    /// <summary>Converts a local vector to world coordinates.</summary>
    public Vector3d ToWorld(Vector3d vector) =>
        XAxis.Scale(vector.X).Add(YAxis.Scale(vector.Y)).Add(ZAxis.Scale(vector.Z));

    /// <summary>Expresses a world point in this frame.</summary>
    public Point3d ToLocal(Point3d point) => ToLocal(Vector(point).Subtract(Vector(Origin))).AsPoint();

    /// <summary>Expresses a world vector in this frame.</summary>
    public Vector3d ToLocal(Vector3d vector) => new(vector.Dot(XAxis), vector.Dot(YAxis), vector.Dot(ZAxis));

    /// <summary>Evaluates a parameter point on the frame's XY plane in world coordinates.</summary>
    public Point3d EvaluatePlane(Point2d coordinates) =>
        Origin.Along(XAxis, coordinates.X).Along(YAxis, coordinates.Y);

    /// <summary>Projects a world point to coordinates on the frame's XY plane.</summary>
    public Point2d DropToPlane(Point3d point)
    {
        var offset = point.OffsetFrom(Origin);
        return new(offset.Dot(XAxis), offset.Dot(YAxis));
    }

    /// <summary>Reflects a world point in the XY plane of this frame.</summary>
    public Point3d Reflect(Point3d point)
    {
        var normal = ZAxis;
        var offset = Vector(point).Subtract(Vector(Origin)).Dot(normal);
        return Vector(point).Subtract(normal.Scale(2.0 * offset)).AsPoint();
    }

    /// <summary>Reflects a world vector in the orientation of this frame's XY plane.</summary>
    public Vector3d Reflect(Vector3d vector)
    {
        var normal = ZAxis;
        return vector.Subtract(normal.Scale(2.0 * vector.Dot(normal)));
    }

    /// <summary>Translates the frame by a world vector.</summary>
    public Frame3d Translate(Vector3d offset) => new(Vector(Origin).Add(offset).AsPoint(), XAxis, YAxis);

    /// <summary>Rotates the frame around a world direction through the world origin, using radians.</summary>
    /// <remarks>For a zero direction, SMLib falls back to the world X axis.</remarks>
    public Frame3d Rotate(Vector3d direction, double radians)
    {
        if (!double.IsFinite(radians))
            throw new ArgumentOutOfRangeException(nameof(radians));
        if (!direction.TryUnitize(out var axis))
            axis = UnitX;
        var (sin, cos) = Math.SinCos(radians);
        var t = 1.0 - cos;
        var xAxis = new Vector3d(
            t * axis.X * axis.X + cos, t * axis.X * axis.Y + sin * axis.Z, t * axis.X * axis.Z - sin * axis.Y);
        var yAxis = new Vector3d(
            t * axis.Y * axis.X - sin * axis.Z, t * axis.Y * axis.Y + cos, t * axis.Y * axis.Z + sin * axis.X);
        xAxis.TryUnitize(out xAxis);
        yAxis.TryUnitize(out yAxis);
        yAxis = xAxis.Cross(yAxis).Cross(xAxis);
        yAxis.TryUnitize(out yAxis);
        return TryCreate(default, xAxis, yAxis, out var rotation) ? Then(rotation) : this;
    }

    /// <summary>Rotates the frame about the world axis through the supplied center, using radians.</summary>
    public Frame3d Rotate(Point3d center, Vector3d direction, double radians) =>
        Translate(Vector(center).Scale(-1)).Rotate(direction, radians).Translate(Vector(center));

    /// <summary>Returns the composition that applies this frame and then the supplied frame.</summary>
    public Frame3d Then(Frame3d next) => new(next.ToWorld(Origin), next.ToWorld(XAxis), next.ToWorld(YAxis));

    /// <summary>Returns the frame that converts world coordinates into this frame's local coordinates.</summary>
    public Frame3d Inverse()
    {
        var zAxis = ZAxis;
        return new Frame3d(
            ToLocal(Vector(Origin)).Scale(-1).AsPoint(),
            new Vector3d(XAxis.X, YAxis.X, zAxis.X),
            new Vector3d(XAxis.Y, YAxis.Y, zAxis.Y));
    }

    /// <summary>Applies successive world X, Y and Z rotations in radians, then places the origin.</summary>
    public static Frame3d FromEulerAngles(double xRadians, double yRadians, double zRadians, Point3d origin = default) =>
        Identity.Rotate(UnitX, xRadians).Rotate(UnitY, yRadians).Rotate(UnitZ, zRadians).Translate(Vector(origin));

    /// <summary>Decomposes the orientation into successive world X, Y and Z rotations in radians.</summary>
    public (double X, double Y, double Z) ToEulerAngles() => DecomposeEulerAngles(XAxis, YAxis, ZAxis);

    internal static (double X, double Y, double Z) DecomposeEulerAngles(
        Vector3d xAxis, Vector3d yAxis, Vector3d zAxis)
    {
        var y = Math.Asin(Math.Clamp(-xAxis.Z, -1.0, 1.0));
        return Math.Abs(Math.Cos(y)) > EffectiveZero
            ? (Math.Atan2(yAxis.Z, zAxis.Z), y, Math.Atan2(xAxis.Y, xAxis.X))
            : (0.0, y, Math.Atan2(-yAxis.X, yAxis.Y));
    }

    /// <summary>Writes the column-vector homogeneous matrix in row-major order.</summary>
    public void CopyColumnVectorMatrixTo(Span<double> destination) =>
        CopyMatrix(destination, XAxis, YAxis, ZAxis, Origin);

    /// <summary>Writes the equivalent row-vector homogeneous matrix in row-major order.</summary>
    public void CopyRowVectorMatrixTo(Span<double> destination)
    {
        var x = XAxis;
        var y = YAxis;
        var z = ZAxis;
        ReadOnlySpan<double> coefficients =
            [x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, Origin.X, Origin.Y, Origin.Z, 1];
        coefficients.CopyTo(destination);
    }

    /// <summary>Reads the axes and origin from a row-major homogeneous matrix that acts on row vectors.</summary>
    /// <remarks>The input is assumed orthonormal. The Z row is derived from the X and Y rows.</remarks>
    public static Frame3d FromRowVectorMatrix(ReadOnlySpan<double> matrix)
    {
        if (matrix.Length < 16)
            throw new ArgumentException("A homogeneous matrix requires sixteen elements.", nameof(matrix));

        return new Frame3d(new Point3d(matrix[12], matrix[13], matrix[14]),
            new Vector3d(matrix[0], matrix[1], matrix[2]), new Vector3d(matrix[4], matrix[5], matrix[6]));
    }

    /// <summary>Writes the column-vector matrix for reflection in the frame's XY plane.</summary>
    public void CopyReflectionMatrixTo(Span<double> destination)
    {
        var inverse = Inverse();
        var origin = ToWorld(FlipZ(Vector(inverse.Origin)).AsPoint());
        CopyMatrix(destination, ToWorld(FlipZ(inverse.ToWorld(UnitX))), ToWorld(FlipZ(inverse.ToWorld(UnitY))),
            ToWorld(FlipZ(inverse.ToWorld(UnitZ))), origin);
    }

    /// <summary>Compares the origin and stored axes using SMLib's scale-dependent coordinate tolerance.</summary>
    public bool IsApproximatelyEqualTo(Frame3d other) =>
        Same(Vector(Origin), Vector(other.Origin)) && Same(XAxis, other.XAxis) && Same(YAxis, other.YAxis);

    /// <summary>Checks that the origin and axes equal the world frame within the specified coordinate tolerance.</summary>
    public bool IsIdentity(double tolerance = EffectiveZero) =>
        Within(Vector(Origin), tolerance) && Within(XAxis.Subtract(UnitX), tolerance) && Within(YAxis.Subtract(UnitY), tolerance);

    /// <summary>Checks orthogonality and unit length of the stored axes using SMLib's validity tolerance.</summary>
    public bool IsValid() =>
        Math.Abs(XAxis.Dot(YAxis)) < EffectiveZero
        && Math.Abs(XAxis.LengthSquared - 1.0) < EffectiveZero
        && Math.Abs(YAxis.LengthSquared - 1.0) < EffectiveZero;

    /// <summary>Checks that the two Z axes stay within distance tolerance at their origins and at the supplied offsets.</summary>
    public bool IsCoaxialWith(Frame3d other, double tolerance, double sizeScale) =>
        ContainsAxisSamples(other, Math.Abs(tolerance), sizeScale)
        && other.ContainsAxisSamples(this, Math.Abs(tolerance), sizeScale);

    private bool ContainsAxisSamples(Frame3d other, double tolerance, double sizeScale)
    {
        var axis = ZAxis;
        var displacement = Vector(other.Origin).Subtract(Vector(Origin));
        var offset = other.ZAxis.Scale(sizeScale);
        return DistanceToLine(displacement, axis) <= tolerance
               && DistanceToLine(displacement.Add(offset), axis) <= tolerance
               && DistanceToLine(displacement.Subtract(offset), axis) <= tolerance;
    }

    private static double DistanceToLine(Vector3d displacement, Vector3d direction) =>
        displacement.Cross(direction).Length / direction.Length;

    private static bool NormalizeAxis(Vector3d direction, out Vector3d axis)
    {
        axis = direction;
        return Math.Abs(direction.LengthSquared - 1.0) <= EffectiveZero / 100.0 || direction.TryUnitize(out axis);
    }

    internal static bool TryCreateAxes(
        Vector3d xDirection, Vector3d? yReference, out Vector3d xAxis, out Vector3d yAxis, out Vector3d zAxis)
    {
        yAxis = zAxis = default;
        if (!xDirection.TryUnitize(out xAxis))
            return false;

        var cross = yReference is { } reference ? xAxis.Cross(reference) : default;
        if (cross.LengthSquared <= 1e-24)
        {
            cross = xAxis.Cross(UnitY);
            if (cross.LengthSquared < 1e-24)
                cross = xAxis.Cross(UnitZ);
        }

        return cross.TryUnitize(out zAxis) && zAxis.Cross(xAxis).TryUnitize(out yAxis);
    }

    private static void CopyMatrix(Span<double> destination, Vector3d x, Vector3d y, Vector3d z, Point3d origin)
    {
        ReadOnlySpan<double> coefficients =
            [x.X, y.X, z.X, origin.X, x.Y, y.Y, z.Y, origin.Y, x.Z, y.Z, z.Z, origin.Z, 0, 0, 0, 1];
        coefficients.CopyTo(destination);
    }

    private static Vector3d Vector(Point3d point) => new(point.X, point.Y, point.Z);

    private static Vector3d FlipZ(Vector3d vector) => new(vector.X, vector.Y, -vector.Z);

    private static bool Same(Vector3d first, Vector3d second) =>
        Same(first.X, second.X) && Same(first.Y, second.Y) && Same(first.Z, second.Z);

    private static bool Same(double first, double second) =>
        Math.Abs(first - second) <= EffectiveZero * (1.0 + Math.Max(Math.Abs(first), Math.Abs(second)));

    private static bool Within(Vector3d vector, double tolerance) =>
        Math.Abs(vector.X) <= tolerance && Math.Abs(vector.Y) <= tolerance && Math.Abs(vector.Z) <= tolerance;
}
