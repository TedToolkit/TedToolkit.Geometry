// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the free constructions in solidcore/src/geom/datum.rs.

namespace TedToolkit.Geometry;

/// <summary>The reason that finite datum inputs do not determine the requested geometry.</summary>
public enum DatumFailure
{
    /// <summary>Two planes are parallel within the model tolerance.</summary>
    ParallelPlanes,
    /// <summary>Two lines are parallel, or a third plane is parallel to the line of two others.</summary>
    ParallelLines,
    /// <summary>A line is parallel to the plane it is to intersect.</summary>
    LineParallelToPlane,
    /// <summary>A line lies along the normal of the plane to which a new plane is to be square.</summary>
    LineSquareToPlane,
    /// <summary>Two input points coincide within tolerance.</summary>
    CoincidentPoints,
    /// <summary>The inputs lie on a common line within tolerance.</summary>
    CollinearPoints,
    /// <summary>The point is on the line about which a new plane is to be defined.</summary>
    PointOnAxis,
    /// <summary>Two lines are skew beyond tolerance.</summary>
    NotCoplanar,
    /// <summary>The construction has no nonzero direction.</summary>
    NoDirection,
    /// <summary>The input contains no point to select.</summary>
    NoPoints,
    /// <summary>The analytic support has no axis for the requested construction.</summary>
    NoAxis,
    /// <summary>The analytic support has no unique center.</summary>
    NoCenter,
    /// <summary>The supplied surface is outside the supported analytic kinds.</summary>
    NotAnalytic,
    /// <summary>The facing reference follows the axis within the model tolerance.</summary>
    ReferenceAlongAxis,
    /// <summary>The cone foot or facing station has no regular answer away from the apex.</summary>
    BehindApex,
    /// <summary>The face's local projection did not produce a finite point.</summary>
    ProjectionDidNotConverge,
    /// <summary>The body supplies no vertex.</summary>
    NoVertex,
    /// <summary>The curve has no certified straight support.</summary>
    NotStraight,
    /// <summary>The curve has no exact circle definition.</summary>
    NotCircular,
    /// <summary>The requested fraction is outside the closed unit interval.</summary>
    PastEnd,
    /// <summary>The arc-length solve could not locate a parameter within the available error budget.</summary>
    ArcLengthNotSolved,
    /// <summary>The computed length enclosure exceeds the available error budget.</summary>
    LengthBelowFloor,
    /// <summary>Successive pieces of a curve chain are separated by more than the linear tolerance.</summary>
    ChainNotConnected,
}

/// <summary>The category shared by datum failures with the same kind of refusal.</summary>
public enum DatumFailureKind
{
    /// <summary>The input does not supply the geometry required for this datum.</summary>
    InvalidInput,
    /// <summary>The requested parameter is outside the datum's domain.</summary>
    OutsideDomain,
    /// <summary>The inputs do not determine a usable construction or its solver did not resolve one.</summary>
    Degenerate,
}

/// <summary>An input geometry that cannot define a unique datum.</summary>
public sealed class DatumConstructionException : InvalidOperationException
{
    internal DatumConstructionException(DatumFailure reason, string message, BrepFaceId? face = null, Exception? inner = null,
        BrepEdgeId? edge = null, int? afterPiece = null, double? fraction = null, double? requestedAccuracy = null,
        double? reachedBound = null)
        : base(message, inner)
    {
        Reason = reason;
        Face = face;
        Edge = edge;
        AfterPiece = afterPiece;
        Fraction = fraction;
        RequestedAccuracy = requestedAccuracy;
        ReachedBound = reachedBound;
    }

    /// <summary>The geometric reason that the construction stopped.</summary>
    public DatumFailure Reason { get; }

    /// <summary>The stable category of the failure's reason.</summary>
    /// <remarks>The portable no-vertex refusal is invalid input. A local projection without a result is degenerate,
    /// as is an arc-length solve that cannot resolve a result.</remarks>
    public DatumFailureKind Kind => Reason switch
    {
        DatumFailure.PastEnd => DatumFailureKind.OutsideDomain,
        DatumFailure.NotStraight or DatumFailure.NotCircular or DatumFailure.NoAxis or DatumFailure.NoCenter or
            DatumFailure.NotAnalytic or DatumFailure.NoPoints or DatumFailure.NoVertex or DatumFailure.ChainNotConnected =>
            DatumFailureKind.InvalidInput,
        DatumFailure.ParallelPlanes or DatumFailure.ParallelLines or DatumFailure.LineParallelToPlane or
            DatumFailure.LineSquareToPlane or DatumFailure.CoincidentPoints or DatumFailure.CollinearPoints or
            DatumFailure.PointOnAxis or DatumFailure.NotCoplanar or DatumFailure.ReferenceAlongAxis or DatumFailure.BehindApex or
            DatumFailure.ArcLengthNotSolved or DatumFailure.LengthBelowFloor or DatumFailure.NoDirection or
            DatumFailure.ProjectionDidNotConverge => DatumFailureKind.Degenerate,
        _ => throw new InvalidOperationException("The datum failure has an unknown reason."),
    };

    /// <summary>The face associated with the failure, when the query selected a face.</summary>
    public BrepFaceId? Face { get; }

    /// <summary>The selected edge, when the refusal concerns the edge's representation.</summary>
    public BrepEdgeId? Edge { get; }

    /// <summary>The zero-based index of the piece before a break in a curve chain.</summary>
    public int? AfterPiece { get; }

    /// <summary>The rejected fraction, when it lies outside the closed unit interval.</summary>
    public double? Fraction { get; }

    /// <summary>The accuracy requested for a query whose enclosure was too wide.</summary>
    public double? RequestedAccuracy { get; }

    /// <summary>The bound reached when the available enclosure exceeded the requested accuracy.</summary>
    public double? ReachedBound { get; }
}

/// <summary>The linear tolerance and model reach used to distinguish datum geometries.</summary>
/// <remarks>Parallelism and squareness measure a drift in model units over the input extent plus the model reach.</remarks>
public readonly record struct DatumTolerances
{
    /// <summary>Creates tolerances from finite nonnegative distances.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Either distance is nonfinite or negative.</exception>
    public DatumTolerances(double linear, double reach)
    {
        if (!(linear >= 0 && double.IsFinite(linear)))
            throw new ArgumentOutOfRangeException(nameof(linear));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        Linear = linear;
        Reach = reach;
    }

    /// <summary>SolidCore's default model tolerance and reach.</summary>
    public static DatumTolerances Default => new(1e-5, 50);

    /// <summary>The zone tolerance used for distances.</summary>
    public double Linear { get; }

    /// <summary>The estimated model size used in directional comparisons.</summary>
    public double Reach { get; }

    /// <summary>Gets the input box's diagonal, at least the linear tolerance, plus the model reach.</summary>
    /// <exception cref="ArgumentException">An input point is nonfinite.</exception>
    public double GetExtent(ReadOnlySpan<Point3d> points)
    {
        if (points.IsEmpty)
            return Linear + Reach;
        var low = points[0];
        var high = low;
        foreach (var point in points)
        {
            if (!point.IsFinite)
                throw new ArgumentException("The points must have finite coordinates.", nameof(points));
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y), Math.Min(low.Z, point.Z));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y), Math.Max(high.Z, point.Z));
        }
        return Math.Max(high.OffsetFrom(low).Length, Linear) + Reach;
    }

    /// <summary>Tests whether an angular sine or cosine gives drift within the linear tolerance over the specified extent.</summary>
    public bool IsTiltWithin(double sineOrCosine, double extent) => Math.Abs(sineOrCosine) * extent <= Linear;
}

/// <summary>Constructs point, line, and planar datums in world coordinates.</summary>
/// <remarks>Line results have unit directions. Plane results are right-handed frames with the Z axis normal to the plane.</remarks>
public static class DatumConstruction
{
    /// <summary>Creates a line by normalizing its finite nonzero direction.</summary>
    /// <exception cref="ArgumentException">The origin or direction is nonfinite.</exception>
    /// <exception cref="DatumConstructionException">The direction is zero.</exception>
    public static Line3d CreateLine(Point3d origin, Vector3d direction)
    {
        CheckFinite([origin, direction.AsPoint()]);
        return new(origin, Unit(direction));
    }

    /// <summary>Creates a line from the first point toward the second.</summary>
    /// <exception cref="DatumConstructionException">The points coincide within the linear tolerance.</exception>
    public static Line3d LineThroughPoints(Point3d first, Point3d second, DatumTolerances? tolerances = null)
    {
        CheckFinite([first, second]);
        var offset = second.OffsetFrom(first);
        if (offset.Length <= Read(tolerances).Linear)
            throw Error(DatumFailure.CoincidentPoints, "The points coincide within tolerance.");
        return new(first, Unit(offset));
    }

    /// <summary>Creates a planar frame with X along the first axis and its normal along the cross product.</summary>
    /// <exception cref="DatumConstructionException">The axes do not determine a direction and a normal.</exception>
    public static Frame3d PlaneFromAxes(Point3d origin, Vector3d xAxis, Vector3d yAxis)
    {
        CheckFinite([origin, xAxis.AsPoint(), yAxis.AsPoint()]);
        var x = Unit(xAxis);
        return Frame(origin, Unit(x.Cross(yAxis)), x);
    }

    /// <summary>Creates a planar frame with its Z along the normal and the kernel's world-axis convention for X.</summary>
    /// <exception cref="DatumConstructionException">The normal has no direction.</exception>
    public static Frame3d PlaneFromNormal(Point3d origin, Vector3d normal)
    {
        CheckFinite([origin, normal.AsPoint()]);
        var n = Unit(normal);
        if (!Frame3d.TryCreateAxes(n, null, out _, out var x, out var y) ||
            !Frame3d.TryReadOrthonormalAxes(origin, x, y, out var frame))
            throw Error(DatumFailure.NoDirection, "The normal does not determine a frame.");
        return frame;
    }

    /// <summary>Creates a planar frame whose X axis is the supplied reference projected into the plane.</summary>
    /// <exception cref="DatumConstructionException">The normal or projected reference has no direction.</exception>
    public static Frame3d PlaneFromNormalAndXAxis(Point3d origin, Vector3d normal, Vector3d xReference)
    {
        CheckFinite([origin, normal.AsPoint(), xReference.AsPoint()]);
        var n = Unit(normal);
        return Frame(origin, n, Unit(xReference.Subtract(n.Scale(n.Dot(xReference)))));
    }

    /// <summary>Intersects two planes. The returned origin is nearest the midpoint of the planes' origins.</summary>
    /// <exception cref="DatumConstructionException">The planes are parallel or do not have a unique finite line.</exception>
    public static Line3d IntersectPlanes(Frame3d first, Frame3d second, DatumTolerances? tolerances = null)
    {
        var tol = Read(tolerances);
        var n = first.ZAxis.Cross(second.ZAxis);
        if (tol.IsTiltWithin(n.Length, tol.GetExtent([first.Origin, second.Origin])))
            throw Error(DatumFailure.ParallelPlanes, "The planes are parallel within tolerance.");
        var direction = Unit(n);
        var middle = first.Origin.Midpoint(second.Origin);
        var point = SolvePlanes(first, second, middle, direction) ??
            throw Error(DatumFailure.ParallelPlanes, "The planes have no finite intersection line.");
        return new(point, direction);
    }

    /// <summary>Intersects three planes in their common point.</summary>
    /// <exception cref="DatumConstructionException">A pair is parallel or the third plane is parallel to the first pair's intersection.</exception>
    public static Point3d IntersectPlanes(Frame3d first, Frame3d second, Frame3d third, DatumTolerances? tolerances = null)
    {
        var tol = Read(tolerances);
        var extent = tol.GetExtent([first.Origin, second.Origin, third.Origin]);
        if (Parallel(first.ZAxis, second.ZAxis, extent, tol) || Parallel(first.ZAxis, third.ZAxis, extent, tol) ||
            Parallel(second.ZAxis, third.ZAxis, extent, tol))
            throw Error(DatumFailure.ParallelPlanes, "Two of the planes are parallel within tolerance.");
        var intersection = IntersectPlanes(first, second, tol);
        if (tol.IsTiltWithin(intersection.Direction.Dot(third.ZAxis), extent))
            throw Error(DatumFailure.ParallelLines, "The third plane is parallel to the first pair's intersection.");
        return SolvePlanes(first, second, third.Origin, third.ZAxis) ??
            throw Error(DatumFailure.ParallelLines, "The three planes have no finite common point.");
    }

    /// <summary>Intersects an infinite line with a plane.</summary>
    /// <exception cref="DatumConstructionException">The line is parallel to the plane within tolerance.</exception>
    public static Point3d IntersectLineAndPlane(Line3d line, Frame3d plane, DatumTolerances? tolerances = null)
    {
        var axis = CreateLine(line.Origin, line.Direction);
        var tol = Read(tolerances);
        var denominator = axis.Direction.Dot(plane.ZAxis);
        if (tol.IsTiltWithin(denominator, tol.GetExtent([axis.Origin, plane.Origin])))
            throw Error(DatumFailure.LineParallelToPlane, "The line is parallel to the plane within tolerance.");
        return Finite(axis.Evaluate(plane.Origin.GetSignedProjection(axis.Origin, plane.ZAxis) / denominator));
    }

    /// <summary>Gets the midpoint and gap of the common perpendicular of two infinite lines.</summary>
    /// <exception cref="DatumConstructionException">The lines are parallel within tolerance.</exception>
    /// <exception cref="ArithmeticException">The common perpendicular is outside the finite solve range.</exception>
    public static (Point3d Midpoint, double Gap) ClosestLines(Line3d first, Line3d second, DatumTolerances? tolerances = null)
    {
        var a = CreateLine(first.Origin, first.Direction);
        var b = CreateLine(second.Origin, second.Direction);
        var tol = Read(tolerances);
        if (Parallel(a.Direction, b.Direction, tol.GetExtent([a.Origin, b.Origin]), tol))
            throw Error(DatumFailure.ParallelLines, "The lines are parallel within tolerance.");
        if (!a.TryGetClosestParameters(b, out var parameters))
            throw new ArithmeticException("The common perpendicular could not be computed.");
        var pa = Finite(a.Evaluate(parameters.FirstParameter));
        var pb = Finite(b.Evaluate(parameters.SecondParameter));
        var gap = pb.OffsetFrom(pa).Length;
        if (!double.IsFinite(gap))
            throw new ArithmeticException("The line gap is outside the finite range.");
        return (pa.Midpoint(pb), gap);
    }

    /// <summary>Creates the plane containing two intersecting or distinct parallel lines within tolerance.</summary>
    /// <exception cref="DatumConstructionException">The lines coincide or are skew.</exception>
    public static Frame3d PlaneThroughLines(Line3d first, Line3d second, DatumTolerances? tolerances = null)
    {
        var a = CreateLine(first.Origin, first.Direction);
        var b = CreateLine(second.Origin, second.Direction);
        var tol = Read(tolerances);
        var normal = a.Direction.Cross(b.Direction);
        if (tol.IsTiltWithin(normal.Length, tol.GetExtent([a.Origin, b.Origin])))
        {
            if (a.ClosestPointTo(b.Origin).Distance <= tol.Linear)
                throw Error(DatumFailure.CollinearPoints, "The two lines coincide within tolerance.");
            normal = a.Direction.Cross(b.Origin.OffsetFrom(a.Origin));
        }
        else if (ClosestLines(a, b, tol).Gap > tol.Linear)
        {
            throw Error(DatumFailure.NotCoplanar, "The lines are skew beyond tolerance.");
        }
        return Frame(a.Origin, Unit(normal), a.Direction);
    }

    /// <summary>Creates the plane through three points with its X axis from the first point toward the second.</summary>
    /// <exception cref="DatumConstructionException">Two points coincide or the points are collinear within tolerance.</exception>
    public static Frame3d PlaneThroughPoints(Point3d first, Point3d second, Point3d third, DatumTolerances? tolerances = null)
    {
        CheckFinite([first, second, third]);
        var tol = Read(tolerances).Linear;
        var ab = second.OffsetFrom(first);
        var ac = third.OffsetFrom(first);
        if (ab.Length <= tol || ac.Length <= tol || third.OffsetFrom(second).Length <= tol)
            throw Error(DatumFailure.CoincidentPoints, "Two of the points coincide within tolerance.");
        if (new Line3d(first, ab).ClosestPointTo(third).Distance <= tol)
            throw Error(DatumFailure.CollinearPoints, "The three points lie on one line within tolerance.");
        return Frame(first, Unit(ab.Cross(ac)), Unit(ab));
    }

    /// <summary>Creates the plane containing a line and an off-axis point.</summary>
    /// <exception cref="DatumConstructionException">The point lies on the line within tolerance.</exception>
    public static Frame3d PlaneThroughLineAndPoint(Line3d line, Point3d point, DatumTolerances? tolerances = null)
    {
        CheckFinite([point]);
        var axis = CreateLine(line.Origin, line.Direction);
        if (axis.ClosestPointTo(point).Distance <= Read(tolerances).Linear)
            throw Error(DatumFailure.PointOnAxis, "The point lies on the line within tolerance.");
        return Frame(axis.Origin, Unit(axis.Direction.Cross(point.OffsetFrom(axis.Origin))), axis.Direction);
    }

    /// <summary>Creates the midpoint plane for parallel planes or the bisector continuous with that plane for an intersecting pair.</summary>
    public static Frame3d Midplane(Frame3d first, Frame3d second, DatumTolerances? tolerances = null)
    {
        var tol = Read(tolerances);
        if (Parallel(first.ZAxis, second.ZAxis, tol.GetExtent([first.Origin, second.Origin]), tol))
        {
            var height = second.Origin.GetSignedProjection(first.Origin, first.ZAxis);
            return Frame(first.Origin.Along(first.ZAxis, height * .5), first.ZAxis, first.XAxis);
        }
        var intersection = IntersectPlanes(first, second, tol);
        var sign = first.ZAxis.Dot(second.ZAxis) > 0 ? 1 : -1;
        return Frame(intersection.Origin, Unit(first.ZAxis.Add(second.ZAxis.Scale(sign))), intersection.Direction);
    }

    /// <summary>Creates the plane through a line and perpendicular to a reference plane.</summary>
    /// <exception cref="DatumConstructionException">The line is already square to the reference plane.</exception>
    public static Frame3d PerpendicularPlaneThroughLine(Frame3d plane, Line3d line, DatumTolerances? tolerances = null)
    {
        var axis = CreateLine(line.Origin, line.Direction);
        var tol = Read(tolerances);
        var normal = axis.Direction.Cross(plane.ZAxis);
        if (tol.IsTiltWithin(normal.Length, tol.GetExtent([plane.Origin, axis.Origin])))
            throw Error(DatumFailure.LineSquareToPlane, "The line is square to the reference plane.");
        return Frame(axis.Origin, Unit(normal), axis.Direction);
    }

    /// <summary>Creates a plane through the supplied point with its normal along the line.</summary>
    public static Frame3d PlaneSquareToLine(Line3d line, Point3d point) =>
        PlaneFromNormal(point, CreateLine(line.Origin, line.Direction).Direction);

    /// <summary>Translates the reference plane along its normal until it contains the supplied point.</summary>
    public static Frame3d MovePlaneThroughPoint(Frame3d plane, Point3d point)
    {
        CheckFinite([point, plane.Origin]);
        var translation = plane.ZAxis.Scale(point.GetSignedProjection(plane.Origin, plane.ZAxis));
        return Frame(plane.Origin.Along(translation, 1), plane.ZAxis, plane.XAxis);
    }

    /// <summary>Rotates the plane and its frame about the infinite world-space line by the specified angle in radians.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle is nonfinite.</exception>
    public static Frame3d RotatePlane(Frame3d plane, Line3d axis, double angleRadians)
    {
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        var line = CreateLine(axis.Origin, axis.Direction);
        var turned = plane.Rotate(line.Origin, line.Direction, angleRadians);
        Finite(turned.Origin);
        return turned;
    }

    /// <summary>Gets the arithmetic mean of two or more finite points.</summary>
    /// <exception cref="ArgumentException">There are fewer than two points or a point is nonfinite.</exception>
    public static Point3d Centroid(ReadOnlySpan<Point3d> points)
    {
        if (points.Length < 2)
            throw new ArgumentException("At least two points are required.", nameof(points));
        CheckFinite(points);
        var sum = default(Vector3d);
        foreach (var point in points)
            sum = sum.Add(point.OffsetFrom(default));
        return Finite(sum.Scale(1d / points.Length).AsPoint());
    }

    /// <summary>Gets the index and distance of the nearest point. Equal distances choose the lowest index.</summary>
    /// <exception cref="DatumConstructionException">The point collection is empty.</exception>
    public static (int Index, double Distance) NearestPoint(ReadOnlySpan<Point3d> points, Point3d target)
    {
        if (points.IsEmpty)
            throw Error(DatumFailure.NoPoints, "There are no points to choose from.");
        CheckFinite(points);
        CheckFinite([target]);
        var best = 0;
        var distance = points[0].OffsetFrom(target).Length;
        for (var i = 1; i < points.Length; i++)
        {
            var gap = points[i].OffsetFrom(target).Length;
            if (gap < distance)
            {
                best = i;
                distance = gap;
            }
        }
        return (best, distance);
    }

    private static Point3d? SolvePlanes(Frame3d first, Frame3d second, Point3d origin, Vector3d n3)
    {
        var a = first.ZAxis;
        var b = second.ZAxis;
        var det = a.X * b.Y * n3.Z - a.X * b.Z * n3.Y + a.Y * b.Z * n3.X - a.Y * b.X * n3.Z +
            a.Z * b.X * n3.Y - a.Z * b.Y * n3.X;
        if (!double.IsFinite(det) || det == 0)
            return null;
        var point = b.Cross(n3).Scale(first.Origin.GetSignedProjection(default, a))
            .Add(n3.Cross(a).Scale(second.Origin.GetSignedProjection(default, b)))
            .Add(a.Cross(b).Scale(origin.GetSignedProjection(default, n3))).Divide(det).AsPoint();
        return point.IsFinite ? point : null;
    }

    private static Frame3d Frame(Point3d origin, Vector3d normal, Vector3d x)
    {
        if (!Frame3d.TryReadOrthonormalAxes(Finite(origin), x, normal.Cross(x), out var frame))
            throw Error(DatumFailure.NoDirection, "The directions do not determine an orthonormal frame.");
        return frame;
    }

    private static DatumTolerances Read(DatumTolerances? tolerances) => tolerances ?? DatumTolerances.Default;

    private static bool Parallel(Vector3d a, Vector3d b, double extent, DatumTolerances tol) =>
        tol.IsTiltWithin(a.Cross(b).Length, extent);

    private static Vector3d Unit(Vector3d direction) => direction.TryNormalizeDirection(out var unit)
        ? unit : throw Error(DatumFailure.NoDirection, "The direction must be finite and nonzero.");

    private static Point3d Finite(Point3d result) => result.IsFinite
        ? result : throw new ArithmeticException("The constructed point is outside the finite range.");

    private static void CheckFinite(ReadOnlySpan<Point3d> points)
    {
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("All supplied coordinates must be finite.");
    }

    private static DatumConstructionException Error(DatumFailure reason, string message) => new(reason, message);
}
