// Adapts RotationalSweepGeometry in SolidCore. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An edge revolved about an axis, with the roles of its sheet boundaries.</summary>
/// <param name="Sheet">The resulting sheet. All edge IDs below belong to this snapshot.</param>
/// <param name="SourceBoundary">The original position of the profile, or null for a full disk.</param>
/// <param name="RotatedBoundary">The far profile, or null when a full turn identifies it with the original.</param>
/// <param name="StartOrbit">The boundary traced by the start vertex, or null for a stationary start.</param>
/// <param name="EndOrbit">The boundary traced by the end vertex, or null for a stationary end or a closed profile.</param>
/// <param name="Normal">The oriented sheet normal at the original end of the sweep.</param>
public sealed record BrepRevolvedEdgeSheet(Brep Sheet, BrepEdgeId? SourceBoundary, BrepEdgeId? RotatedBoundary,
    BrepEdgeId? StartOrbit, BrepEdgeId? EndOrbit, Vector3d Normal);

/// <summary>Represents a classified refusal to revolve an edge into a sheet.</summary>
public enum BrepRevolvedEdgeSheetRefusal
{
    /// <summary>The interior of a straight edge passes through the rotation axis.</summary>
    EdgeCrossesRotationAxis,
}

public sealed partial class Brep
{
    /// <summary>Revolves one trimmed edge through a signed angle into a detached sheet.</summary>
    /// <param name="edge">The source edge in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed angle in radians, up to one full turn in either direction.</param>
    /// <param name="result">The sheet with its boundary roles on success.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>True when the edge has an exact spline form and its revolution produces a sheet.</returns>
    /// <remarks>Profile endpoints and isolated tangent points may touch the rotation axis. An interior axis
    /// crossing, a stationary edge, and a zero angle produce no sheet. Planar radial sweeps use the plane orientation opposite the
    /// oriented axis. A full rotation with one radial endpoint at the axis produces a disk with a single circular edge.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, axis, or angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRevolveEdgeAsSheet(BrepEdgeId edge, Line3d axis, double angleRadians,
        [NotNullWhen(true)] out BrepRevolvedEdgeSheet? result, CancellationToken cancellationToken = default) =>
        TryRevolveEdgeAsSheetCore(edge, axis, angleRadians, classifyRefusal: false, out result, out _, cancellationToken);

    /// <summary>Revolves one trimmed edge through a signed angle and reports a certified rotation-axis crossing.</summary>
    /// <param name="edge">The source edge in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed angle in radians, up to one full turn in either direction.</param>
    /// <param name="result">The detached sheet with its boundary roles on success, otherwise <see langword="null"/>.</param>
    /// <param name="refusal">The classified refusal, or <see langword="null"/> on success or when no cause was classified.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>True when the edge has an exact spline form and its revolution produces a sheet.</returns>
    /// <remarks>Axis crossings are classified for certified interior intersections on whole <see cref="LineSegment3d"/> edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge, axis, or angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRevolveEdgeAsSheet(BrepEdgeId edge, Line3d axis, double angleRadians,
        [NotNullWhen(true)] out BrepRevolvedEdgeSheet? result, out BrepRevolvedEdgeSheetRefusal? refusal,
        CancellationToken cancellationToken = default) =>
        TryRevolveEdgeAsSheetCore(edge, axis, angleRadians, classifyRefusal: true, out result, out refusal, cancellationToken);

    private bool TryRevolveEdgeAsSheetCore(BrepEdgeId edge, Line3d axis, double angleRadians, bool classifyRefusal,
        [NotNullWhen(true)] out BrepRevolvedEdgeSheet? result, out BrepRevolvedEdgeSheetRefusal? refusal,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireEdgeForQuery(edge);
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        result = null;
        refusal = null;
        if (angleRadians == 0 || source.Curve is null || source.StartVertex is not { } start || source.EndVertex is not { } end ||
            !(source.Interval.Length > 0))
            return false;

        try
        {
            var from = GetVertex(start);
            var to = GetVertex(end);
            var frame = Frame3d.FromPlane(direction, 0).Translate(axis.Origin.OffsetFrom(default));
            var profile = BrepCurveGeometry.ToBoundedSpline(source, tolerance: 0);
            var startPoint = profile.Evaluate(profile.DomainStart);
            var endPoint = profile.Evaluate(profile.DomainEnd);
            if (startPoint.OffsetFrom(from.Point).Length > Tolerance || endPoint.OffsetFrom(to.Point).Length > Tolerance)
                return false;
            if (CrossesSweepAxis(profile, frame, Tolerance))
            {
                if (classifyRefusal && CertifiesStraightRotationAxisCrossing(source, axis))
                    refusal = BrepRevolvedEdgeSheetRefusal.EdgeCrossesRotationAxis;
                return false;
            }

            var first = frame.ToLocal(startPoint);
            var last = frame.ToLocal(endPoint);
            var firstRadius = double.Hypot(first.X, first.Y);
            var lastRadius = double.Hypot(last.X, last.Y);
            var planar = profile.TryReadOffsetLine(Tolerance / 1000, out var chord) &&
                chord.TryNormalizeDirection(out var lineDirection) && Math.Abs(lineDirection.Dot(direction)) <= 1e-10;
            var fullTurn = Math.Abs(angleRadians) == Math.Tau;
            var firstOnAxis = firstRadius <= Tolerance;
            var lastOnAxis = lastRadius <= Tolerance;
            if (fullTurn && planar && firstOnAxis != lastOnAxis && Math.Abs(first.Z - last.Z) <= Tolerance)
                return TryBuildRevolvedDisk(frame, firstOnAxis ? to : from, firstOnAxis, out result);

            if (profile.TryReadOffsetCircle(Tolerance / 1000, out var circle, out _) &&
                circle.Frame.ZAxis.Cross(direction).Length <= 1e-10 &&
                circle.Center.OffsetFrom(axis.Origin).Cross(direction).Length <= Tolerance)
                return false;

            var degrees = fullTurn ? 360 : Math.Abs(angleRadians) * (180 / Math.PI);
            var surface = BSplineSurface.CreateRevolutionSector(profile, frame, new(0, degrees));
            if (!surface.TryEvaluateNormal(surface.DomainU.Start, surface.DomainV.Start, out var natural))
                return false;
            var normal = planar ? direction.Scale(-1) : natural;
            cancellationToken.ThrowIfCancellationRequested();
            var sheet = BrepPrimitives.CreateSurfaceSheetCore(surface, null, null, Tolerance,
                firstSideIsReversed: normal.Dot(natural) < 0, mass: null, out var sides);
            if (sides[3] is not { } baseProfile || sides[1] is not { } movedProfile || (baseProfile == movedProfile) != fullTurn)
                return false;
            var firstOrbit = sides[0];
            var lastOrbit = start == end || sides[2] == firstOrbit ? null : sides[2];
            SetSweepBoundaryTolerance(sheet, baseProfile, source.Tolerance);
            SetSweepBoundaryTolerance(sheet, movedProfile, source.Tolerance);
            SetSweepBoundaryTolerance(sheet, firstOrbit, from.Tolerance, includeVertices: true);
            SetSweepBoundaryTolerance(sheet, lastOrbit, to.Tolerance, includeVertices: true);
            result = new(sheet, baseProfile, fullTurn ? null : movedProfile, firstOrbit, lastOrbit, normal);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool CertifiesStraightRotationAxisCrossing(BrepEdge source, Line3d axis)
    {
        if (source.Curve is not LineSegment3d line || source.Interval != new ParameterInterval(0, 1) ||
            !TryReadExactDisplacement(line.Start, axis.Origin, out var first) ||
            !TryReadExactDisplacement(line.End, axis.Origin, out var last) ||
            !FloatingPointExpansion.TryDeterminant(first, last, axis.Direction, out var determinant) ||
            !FloatingPointExpansion.IsZero(determinant) ||
            !FloatingPointExpansion.TryCross(first, axis.Direction, out var firstRadial) ||
            !FloatingPointExpansion.TryCross(last, axis.Direction, out var lastRadial))
            return false;

        // In the same axial plane, a strict reversal proves a single crossing between the segment endpoints.
        return Opposite(firstRadial.X, lastRadial.X) || Opposite(firstRadial.Y, lastRadial.Y) ||
            Opposite(firstRadial.Z, lastRadial.Z);

        static bool Opposite(double[] firstExpansion, double[] lastExpansion) =>
            firstExpansion.All(double.IsFinite) && lastExpansion.All(double.IsFinite) &&
            FloatingPointExpansion.Sign(firstExpansion) * FloatingPointExpansion.Sign(lastExpansion) < 0;
    }

    private static bool TryReadExactDisplacement(Point3d point, Point3d origin, out Vector3d offset)
    {
        var (x, xResidual) = FloatingPointExpansion.AddWithResidual(point.X, -origin.X);
        var (y, yResidual) = FloatingPointExpansion.AddWithResidual(point.Y, -origin.Y);
        var (z, zResidual) = FloatingPointExpansion.AddWithResidual(point.Z, -origin.Z);
        offset = new(x, y, z);
        return offset.IsFinite && xResidual == 0 && yResidual == 0 && zResidual == 0;
    }

    private static bool CrossesSweepAxis(BSplineCurve profile, Frame3d frame, double tolerance)
    {
        var radial = ProjectSweepProfileToRadius(profile, frame).Reparameterize(new(0, 1));
        var contacts = radial.SolvePoint(default, new(CurvePointQuery.Intersect, tolerance));
        var boundary = Math.Min(tolerance / (profile.DomainEnd - profile.DomainStart), .125);
        var radialScale = 0d;
        foreach (var point in radial.ControlPoints)
            radialScale = Math.Max(radialScale, double.Hypot(point.X, point.Y));
        var roundoff = 1e-12 * radialScale;
        Span<Vector3d> derivatives = profile.Degree <= 32 ? stackalloc Vector3d[profile.Degree] : new Vector3d[profile.Degree];
        foreach (var contact in contacts)
        {
            if (contact.Parameters.Max <= boundary || contact.Parameters.Min >= 1 - boundary)
                continue;
            if (contact.IsRange ||
                !TryRadialDirection(radial, contact.Parameters.Min, SplineKnotSide.Left, roundoff, derivatives, out var before) ||
                !TryRadialDirection(radial, contact.Parameters.Min, SplineKnotSide.Right, roundoff, derivatives, out var after) ||
                before.Dot(after) < 0)
                return true;
        }
        return false;
    }

    private static BSplineCurve ProjectSweepProfileToRadius(BSplineCurve profile, Frame3d frame)
    {
        var points = profile.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
        {
            var local = frame.ToLocal(points[i]);
            points[i] = new(local.X, local.Y, 0);
        }
        return BSplineCurve.CreateUnclamped(profile.Degree, points, profile.Knots, profile.Weights);
    }

    private static bool TryRadialDirection(BSplineCurve curve, double parameter, SplineKnotSide side, double roundoff,
        Span<Vector3d> derivatives, out Vector3d direction)
    {
        curve.EvaluateDerivatives(parameter, derivatives, side);
        for (var i = 0; i < derivatives.Length; i++)
            if (derivatives[i].TryGetLengthAndDirection(out var length, out direction) && length > roundoff)
            {
                if (side == SplineKnotSide.Left && (i & 1) == 0)
                    direction = direction.Scale(-1);
                return true;
            }
        direction = default;
        return false;
    }

    private bool TryBuildRevolvedDisk(Frame3d frame, BrepVertex moving, bool firstOnAxis,
        [NotNullWhen(true)] out BrepRevolvedEdgeSheet? result)
    {
        result = null;
        var axis = new Line3d(frame.Origin, frame.ZAxis);
        if (!TryBuildVertexOrbit(moving.Point, axis, frame.ZAxis, Math.Tau, 0, out var circle))
            return false;
        var disk = BrepPrimitives.CreatePlanarCircle(circle.Circle.Frame, circle.Circle.Radius);
        disk = BrepStitcher.FlipFaces(disk, [new(0)], preserveSpatialSides: false);
        SetSweepBoundaryTolerance(disk, new BrepEdgeId(0), moving.Tolerance, includeVertices: true);
        result = new(disk.WithTolerance(Tolerance), null, null, firstOnAxis ? null : new BrepEdgeId(0),
            firstOnAxis ? new BrepEdgeId(0) : null, frame.ZAxis.Scale(-1));
        return true;
    }
}
