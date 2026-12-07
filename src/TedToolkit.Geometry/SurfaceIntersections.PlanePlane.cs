// Adapts SolidCore's plane/p2.rs intersection and exact piece clipping.

namespace TedToolkit.Geometry;

/// <summary>The dimension of the common portion of two affine plane rectangles.</summary>
public enum PlanePlaneIntersectionKind
{
    /// <summary>The rectangles have no common point.</summary>
    None,
    /// <summary>The rectangles share an isolated point.</summary>
    Point,
    /// <summary>The rectangles share a nonzero-length straight segment.</summary>
    Segment,
    /// <summary>The rectangles share a convex polygon of positive area.</summary>
    Region,
}

/// <summary>The bounded intersection of two affine plane charts.</summary>
public sealed class PlanePlaneIntersection
{
    private readonly SurfaceIntersectionSample[] _vertices;

    internal PlanePlaneIntersection(PlanePlaneIntersectionKind kind, bool coincident, SurfaceIntersectionSample[] vertices,
        double liftDeviationBound)
    {
        Kind = kind;
        SupportingPlanesCoincident = coincident;
        _vertices = vertices;
        LiftDeviationBound = liftDeviationBound;
    }

    /// <summary>Gets whether the intersection is empty, a point, a segment, or a region.</summary>
    public PlanePlaneIntersectionKind Kind { get; }

    /// <summary>Gets whether the planes agree within angular and model tolerances over the supplied rectangles.</summary>
    public bool SupportingPlanesCoincident { get; }

    /// <summary>Gets the point, segment ends, or polygon vertices, with parameters in both original charts.</summary>
    /// <remarks>A region is counterclockwise in the first chart and omits the repeated closing vertex.</remarks>
    public ReadOnlySpan<SurfaceIntersectionSample> Vertices => _vertices;

    /// <summary>Gets the spatial section when the result is a segment.</summary>
    public LineSegment3d? Segment => Kind == PlanePlaneIntersectionKind.Segment
        ? new(_vertices[0].Point, _vertices[1].Point) : null;

    /// <summary>Gets the enclosed model-space deviation of either affine lift across the result.</summary>
    public double LiftDeviationBound { get; }
}

public static partial class SurfaceIntersections
{
    private const double PlaneParallelAngle = 1e-8;
    private const double PlaneClipRoundoff = 32 * 2.220446049250313e-16;

    /// <summary>Intersects two affine plane rectangles.</summary>
    /// <param name="first">The first plane, including its scale and skew.</param>
    /// <param name="firstDomain">A finite positive-area rectangle in the first plane's original coordinates.</param>
    /// <param name="second">The second plane, including its scale and skew.</param>
    /// <param name="secondDomain">A finite positive-area rectangle in the second plane's original coordinates.</param>
    /// <param name="tolerance">The finite positive model distance for coincidence and the two affine lifts.</param>
    /// <returns>The clipped segment, isolated contact, or convex common region, with both parameterizations.</returns>
    /// <remarks>A common region uses positions on the first plane. Both parameterizations interpolate affinely
    /// along segments and across a region. Coincidence uses the distance across both rectangles.</remarks>
    /// <exception cref="ArgumentNullException">Either plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The section cannot be represented within tolerance.</exception>
    public static PlanePlaneIntersection IntersectPlanes(PlanarSurface3d first, Bounds2d firstDomain,
        PlanarSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        ValidatePlaneRectangle(firstDomain, nameof(firstDomain));
        ValidatePlaneRectangle(secondDomain, nameof(secondDomain));
        var a = new PlaneRectangle(first, firstDomain);
        var b = new PlaneRectangle(second, secondDomain);
        var cross = a.Normal.Cross(b.Normal);
        var sine = cross.Length;
        var delta = b.Center.OffsetFrom(a.Center);
        var (offsetA, reachA) = a.SignedExtent(-1, delta, b.Normal);
        var (offsetB, reachB) = b.SignedExtent(1, delta, a.Normal);
        var coincident = sine < PlaneParallelAngle &&
            Math.Abs(offsetA) + reachA <= tolerance && Math.Abs(offsetB) + reachB <= tolerance;
        if (coincident)
            return IntersectCoplanarRectangles(a, b, delta, tolerance);
        if (sine == 0 || Math.Abs(offsetA) - reachA > tolerance || Math.Abs(offsetB) - reachB > tolerance)
            return new(PlanePlaneIntersectionKind.None, false, [], 0);
        return IntersectPlaneLine(a, b, delta, cross.Divide(sine), -offsetA / sine, tolerance);
    }

    private static PlanePlaneIntersection IntersectPlaneLine(PlaneRectangle a, PlaneRectangle b, Vector3d delta,
        Vector3d direction, double station, double tolerance)
    {
        var shift = direction.Cross(a.Normal).Scale(station);
        var aRoot = a.Project(shift);
        var bRoot = b.Project(shift.Subtract(delta));
        var aRate = a.Project(direction);
        var bRate = b.Project(direction);
        var from = double.NegativeInfinity;
        var to = double.PositiveInfinity;
        if (!ClipPlaneLineAxis(a.Relative.U, aRoot.X, aRate.X, ref from, ref to) ||
            !ClipPlaneLineAxis(a.Relative.V, aRoot.Y, aRate.Y, ref from, ref to) ||
            !ClipPlaneLineAxis(b.Relative.U, bRoot.X, bRate.X, ref from, ref to) ||
            !ClipPlaneLineAxis(b.Relative.V, bRoot.Y, bRate.Y, ref from, ref to))
            return new(PlanePlaneIntersectionKind.None, false, [], 0);

        if (from > to)
        {
            var roundoff = PlaneClipRoundoff * Math.Max(Math.Abs(from), Math.Abs(to));
            if (from - to > Math.Min(roundoff, tolerance / 8))
                return new(PlanePlaneIntersectionKind.None, false, [], 0);
            from = to + (from - to) / 2;
            to = from;
        }
        if (!double.IsFinite(from) || !double.IsFinite(to))
            throw new ArithmeticException("The bounded plane intersection has no finite line interval.");

        var first = ReadVertex(from);
        if (from == to)
            return FinishPlaneIntersection(a, b, false, PlanePlaneIntersectionKind.Point, [first], tolerance);
        var last = ReadVertex(to);
        if (first.Point == last.Point)
            return FinishPlaneIntersection(a, b, false, PlanePlaneIntersectionKind.Point, [first], tolerance);
        return FinishPlaneIntersection(a, b, false, PlanePlaneIntersectionKind.Segment, [first, last], tolerance);

        SurfaceIntersectionSample ReadVertex(double t) => MakePlaneSample(a, b,
            new(Math.FusedMultiplyAdd(t, aRate.X, aRoot.X), Math.FusedMultiplyAdd(t, aRate.Y, aRoot.Y)),
            new(Math.FusedMultiplyAdd(t, bRate.X, bRoot.X), Math.FusedMultiplyAdd(t, bRate.Y, bRoot.Y)));
    }

    internal static bool ClipPlaneLineAxis(ParameterInterval range, double center, double rate, ref double from, ref double to)
    {
        if (rate == 0)
        {
            var roundoff = PlaneClipRoundoff * Math.Max(range.Length, Math.Abs(center));
            return center >= range.Min - roundoff && center <= range.Max + roundoff;
        }
        var enter = ((rate > 0 ? range.Min : range.Max) - center) / rate;
        var leave = ((rate > 0 ? range.Max : range.Min) - center) / rate;
        from = Math.Max(from, enter);
        to = Math.Min(to, leave);
        return true;
    }

    private static SurfaceIntersectionSample MakePlaneSample(PlaneRectangle a, PlaneRectangle b, Point2d first, Point2d second)
    {
        var uvA = a.ToOriginal(first);
        var uvB = b.ToOriginal(second);
        return new(a.Plane.Evaluate(uvA.X, uvA.Y), uvA, uvB);
    }

    private static PlanePlaneIntersection FinishPlaneIntersection(PlaneRectangle a, PlaneRectangle b, bool coincident,
        PlanePlaneIntersectionKind kind, SurfaceIntersectionSample[] vertices, double tolerance)
    {
        var lift = 0d;
        foreach (var vertex in vertices)
        {
            lift = Math.Max(lift, BoundPlaneLift(a.Plane, vertex.FirstParameters, vertex.Point));
            lift = Math.Max(lift, BoundPlaneLift(b.Plane, vertex.SecondParameters, vertex.Point));
        }
        if (!(lift <= tolerance))
            throw new ArithmeticException("The plane parameters cannot be lifted within tolerance.");
        return new(kind, coincident, vertices, lift);
    }

    private static void ValidatePlaneRectangle(Bounds2d domain, string name)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) &&
              domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(name);
    }

    private readonly struct PlaneRectangle
    {
        private readonly Bounds2d _domain;
        private readonly Point2d _middle;

        public PlaneRectangle(PlanarSurface3d plane, Bounds2d domain)
        {
            Plane = plane;
            _domain = domain;
            _middle = new(domain.U.Min + domain.Width / 2, domain.V.Min + domain.Height / 2);
            Relative = new(domain.U.Min - _middle.X, domain.V.Min - _middle.Y, domain.U.Max - _middle.X, domain.V.Max - _middle.Y);
            Center = plane.Evaluate(_middle.X, _middle.Y);
            if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var normal))
                throw new ArithmeticException("The affine plane normal cannot be represented.");
            Normal = normal;
        }

        public PlanarSurface3d Plane { get; }
        public Bounds2d Relative { get; }
        public Point3d Center { get; }
        public Vector3d Normal { get; }

        public Point2d ToOriginal(Point2d point) => _domain.Clamp(new(_middle.X + point.X, _middle.Y + point.Y));

        public Vector3d Displacement(double u, double v) => Plane.AxisU.Scale(u).Add(Plane.AxisV.Scale(v));

        public Point2d Project(Vector3d displacement)
        {
            if (SurfaceProjector.ProjectPlaneDisplacement(Plane, displacement) is { } uv &&
                double.IsFinite(uv.X) && double.IsFinite(uv.Y))
                return uv;
            throw new ArithmeticException("A plane displacement cannot be represented in the affine chart.");
        }

        public (double Offset, double Reach) SignedExtent(double sign, Vector3d displacement, Vector3d otherNormal)
        {
            var offset = sign * displacement.Dot(otherNormal);
            var reach = Relative.U.MaximumMagnitude * Math.Abs(Plane.AxisU.Dot(otherNormal)) +
                        Relative.V.MaximumMagnitude * Math.Abs(Plane.AxisV.Dot(otherNormal));
            if (!double.IsFinite(offset) || !double.IsFinite(reach))
                throw new ArithmeticException("The projected plane extent exceeds the finite range.");
            return (offset, reach);
        }
    }
}
