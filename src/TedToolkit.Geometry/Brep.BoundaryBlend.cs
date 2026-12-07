// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the face-edge blend in primitive/primitive_creation/p2/blend.rs and the boundary sampler in surface/surface/p6.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Appends a sampled G2 blend face between two face boundary edges.</summary>
    /// <param name="firstFace">The face supplying the starting tangent plane and curvature.</param>
    /// <param name="firstEdge">The boundary edge of the first face.</param>
    /// <param name="secondFace">The face supplying the finishing tangent plane and curvature.</param>
    /// <param name="secondEdge">The boundary edge of the second face.</param>
    /// <param name="reverseEndTangent">Whether to reverse the transverse derivative at the second rail.</param>
    /// <param name="cancellationToken">Cancels sampling or assembly of the new face.</param>
    /// <returns>The updated snapshot and the ID of its added face.</returns>
    /// <remarks>The blend uses both rails in their increasing edge parameter order. Unit tangent factors are scaled
    /// by the rail separation. The new face has its own boundary topology, and existing IDs and authored radial uses
    /// carry through to the result. Curved-face derivatives are sampled at 101 stations along the rails.</remarks>
    /// <exception cref="ArgumentException">An edge does not bound its specified face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face or edge ID is outside the snapshot.</exception>
    /// <exception cref="ArithmeticException">A boundary frame, section, or surface cannot be computed.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public (Brep Body, BrepFaceId BlendFace) AddBoundaryBlend(BrepFaceId firstFace, BrepEdgeId firstEdge,
        BrepFaceId secondFace, BrepEdgeId secondEdge, bool reverseEndTangent = false, CancellationToken cancellationToken = default) =>
        AddBoundaryBlend(firstFace, firstEdge, secondFace, secondEdge,
            new BoundaryBlendOptions(Direction: reverseEndTangent ? BoundaryBlendDirection.Opposite : BoundaryBlendDirection.Aligned),
            cancellationToken);

    /// <summary>Appends a ruled or derivative-controlled blend face to this snapshot.</summary>
    /// <param name="firstFace">The face supplying the first boundary.</param>
    /// <param name="firstEdge">The boundary edge of the first face.</param>
    /// <param name="secondFace">The face supplying the second boundary.</param>
    /// <param name="secondEdge">The boundary edge of the second face.</param>
    /// <param name="options">The continuity, direction, cusps, and tangent scale.</param>
    /// <param name="cancellationToken">Cancels the construction.</param>
    /// <returns>The updated snapshot and the ID of its added face.</returns>
    /// <seealso cref="CreateBoundaryBlendSurface(BrepFaceId,BrepEdgeId,Brep,BrepFaceId,BrepEdgeId,BoundaryBlendOptions,CancellationToken)"/>
    public (Brep Body, BrepFaceId BlendFace) AddBoundaryBlend(BrepFaceId firstFace, BrepEdgeId firstEdge,
        BrepFaceId secondFace, BrepEdgeId secondEdge, BoundaryBlendOptions options, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(options);
        var surface = CreateBoundaryBlendSurface(firstFace, firstEdge, this, secondFace, secondEdge, options, cancellationToken);
        var tolerance = BlendTolerance(this, GetEdge(firstEdge), GetEdge(secondEdge));
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface, tolerance: tolerance);
        return (BrepStitcher.Compose([this, sheet], preserveRadialOrder: true), new(_faces.Length));
    }

    /// <summary>Builds a spline transition between two face boundary edges.</summary>
    /// <param name="firstFace">The support face in this body.</param>
    /// <param name="firstEdge">The boundary edge of the first support face.</param>
    /// <param name="secondBody">The body supplying the second boundary. It may be this instance.</param>
    /// <param name="secondFace">The support face in the second body.</param>
    /// <param name="secondEdge">The boundary edge of the second support face.</param>
    /// <param name="options">The continuity, direction, cusps, and tangent scale. Null selects the ordinary G2 blend.</param>
    /// <param name="cancellationToken">Cancels sampling and loft construction.</param>
    /// <returns>A spline with both edge curves as exact rails. For ruled blends the rulings run in U.
    /// For other modes the sampled sections run in V.</returns>
    /// <remarks>Derivative blends sample at 101 equally spaced rail fractions. The first rail's interval defines the
    /// longitudinal domain and the second rail is mapped to it by fraction.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentException">An edge does not bound its specified face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, edge ID, or blend option is invalid.</exception>
    /// <exception cref="ArithmeticException">A boundary frame, section, or surface cannot be computed.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BSplineSurface CreateBoundaryBlendSurface(BrepFaceId firstFace, BrepEdgeId firstEdge, Brep secondBody,
        BrepFaceId secondFace, BrepEdgeId secondEdge, BoundaryBlendOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(secondBody);
        return BuildBoundaryBlendSurface(ReadBlendBoundary(firstFace, firstEdge), secondBody,
            secondBody.ReadBlendBoundary(secondFace, secondEdge), options, cancellationToken);
    }

    /// <summary>Builds a spline transition between two explicit face-edge occurrences.</summary>
    /// <param name="firstUse">The first occurrence in this body.</param>
    /// <param name="secondBody">The body supplying the second occurrence. It may be this instance.</param>
    /// <param name="secondUse">The second occurrence in that body.</param>
    /// <param name="options">The continuity, direction, cusps, and tangent scale. Null selects G2.</param>
    /// <param name="cancellationToken">Cancels sampling and loft construction.</param>
    /// <returns>The blend spline with both selected edges as exact rails.</returns>
    /// <remarks>On a periodic seam, the loop and trim indices select the chart boundary and its inward direction.
    /// Both radial sides of the same trim share that direction.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentException">An occurrence has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An occurrence or blend option is invalid.</exception>
    /// <exception cref="ArithmeticException">A boundary frame, section, or surface cannot be computed.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BSplineSurface CreateBoundaryBlendSurface(BrepEdgeUseReference firstUse, Brep secondBody, BrepEdgeUseReference secondUse,
        BoundaryBlendOptions? options = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(secondBody);
        var (firstFace, _, firstEdge) = RequireFaceEdgeUse(firstUse);
        var (secondFace, _, secondEdge) = secondBody.RequireFaceEdgeUse(secondUse);
        return BuildBoundaryBlendSurface((firstFace, firstEdge, firstUse), secondBody,
            (secondFace, secondEdge, secondUse), options, cancellationToken);
    }

    private BSplineSurface BuildBoundaryBlendSurface((BrepFace Face, BrepEdge Edge, BrepEdgeUseReference Use) first, Brep secondBody,
        (BrepFace Face, BrepEdge Edge, BrepEdgeUseReference Use) second, BoundaryBlendOptions? options, CancellationToken cancellationToken)
    {
        options ??= new();
        if (options.Continuity is < BoundaryBlendContinuity.Ruled or > BoundaryBlendContinuity.G3 ||
            (options.Cusps & ~BoundaryBlendCusps.Both) != 0 ||
            options.Direction is < BoundaryBlendDirection.Aligned or > BoundaryBlendDirection.Automatic ||
            !(options.FirstStationTangentFactor >= 0 && double.IsFinite(options.FirstStationTangentFactor)) ||
            !(options.LastStationTangentFactor >= 0 && double.IsFinite(options.LastStationTangentFactor)))
            throw new ArgumentOutOfRangeException(nameof(options));
        cancellationToken.ThrowIfCancellationRequested();
        var tolerance = BlendTolerance(secondBody, first.Edge, second.Edge);
        var rail1 = BrepCurveGeometry.ToBoundedSpline(first.Edge, tolerance).Reparameterize(first.Edge.Interval);
        var rail2 = BrepCurveGeometry.ToBoundedSpline(second.Edge, tolerance).Reparameterize(second.Edge.Interval);
        if (options.Continuity == BoundaryBlendContinuity.Ruled)
        {
            if (rail1.Degree >= 3)
                rail1 = rail1.DampenKnotSpacing(2, 3);
            if (rail2.Degree >= 3)
                rail2 = rail2.DampenKnotSpacing(2, 3);
            return BSplineSurface.CreateRuled(rail1, rail2, SurfaceParameterAxis.U);
        }

        rail2 = rail2.Reparameterize(first.Edge.Interval);
        var opposite = options.Direction == BoundaryBlendDirection.Opposite ||
            options.Direction == BoundaryBlendDirection.Automatic && GuessOppositeBlendDirection(rail1, rail2, first.Edge.Interval);
        var flipStart = (options.Cusps & BoundaryBlendCusps.Start) != 0;
        var flipEnd = ((options.Cusps & BoundaryBlendCusps.End) != 0) ^ opposite;
        var order = (int)options.Continuity;
        var sections = new BSplineCurve[101];
        var sites = new double[sections.Length];
        for (var i = 0; i < sites.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = i / (double)(sites.Length - 1);
            var t = sites[i] = first.Edge.Interval.Evaluate(fraction);
            var p = rail1.Evaluate(t);
            var q = rail2.Evaluate(t);
            var gap = q.OffsetFrom(p);
            var length = gap.Length;
            if (!(length > 1e-12 * (1 + Math.Max(p.MaximumMagnitude, q.MaximumMagnitude)) && double.IsFinite(length)))
                throw new ArithmeticException("The blend rails meet at a section station.");
            var atFirst = LocateBlendStation(first.Edge, p, fraction, tolerance);
            var atSecond = LocateBlendStation(second.Edge, q, fraction, tolerance);
            var factor = options.FirstStationTangentFactor > 0
                ? double.Lerp(options.FirstStationTangentFactor, options.LastStationTangentFactor, fraction)
                : 0;
            var start = SampleBlendBoundary(first, atFirst, gap, length, factor, order, atStart: true, flipStart);
            var end = secondBody.SampleBlendBoundary(second, atSecond, gap.Scale(-1), length, factor, order, atStart: false, flipEnd);
            sections[i] = CreateBlendSection(p, q, start, end, order);
        }
        var surface = BSplineSurface.CreateLoftWithRails(sections, sites, rail1, rail2, intersectionTolerance: tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        return surface;
    }

    private double BlendTolerance(Brep secondBody, BrepEdge first, BrepEdge second) =>
        Math.Max(Math.Max(Tolerance, secondBody.Tolerance), Math.Max(first.Tolerance, second.Tolerance));

    private static bool GuessOppositeBlendDirection(BSplineCurve first, BSplineCurve second, ParameterInterval range)
    {
        var aligned = new CompensatedSum();
        var opposed = new CompensatedSum();
        for (var i = 0; i <= 10; i++)
        {
            var at = range.Evaluate(i / 10d);
            var p = first.Evaluate(at);
            aligned.Add(second.Evaluate(at).OffsetFrom(p).Length);
            opposed.Add(second.Evaluate(range.Evaluate((10 - i) / 10d)).OffsetFrom(p).Length);
        }
        return opposed.Value < aligned.Value;
    }

    private (BrepFace Face, BrepEdge Edge, BrepEdgeUseReference Use) ReadBlendBoundary(BrepFaceId faceId, BrepEdgeId edgeId)
    {
        var face = RequireFaceForQuery(faceId);
        var edge = RequireEdgeForQuery(edgeId);
        for (var i = 0; i < face.Loops.Length; i++)
        {
            var loop = GetLoop(face.Loops[i]);
            for (var j = 0; j < loop.TrimCount; j++)
                if (loop.GetTrim(j).Edge == edgeId)
                    return (face, edge, new(faceId, i, j, false));
        }
        throw new ArgumentException("The edge does not bound the blend face.", nameof(edgeId));
    }

    private (Vector3d First, Vector3d Second, Vector3d Third) SampleBlendBoundary(
        (BrepFace Face, BrepEdge Edge, BrepEdgeUseReference Use) rail, double parameter, Vector3d gap, double length,
        double factor, int order, bool atStart, bool flip)
    {
        if (!TryGetEdgeUseBinormal(rail.Use, parameter, new(rail.Use.Face, false), out var frame, projectWhenTrimMissing: true))
            throw new ArithmeticException("The blend rail has no regular boundary frame.");
        var binormal = atStart ^ flip ? frame.Binormal.Scale(-1) : frame.Binormal;
        var height = gap.Dot(binormal);
        if (atStart ? height < 0 : height > 0)
            gap = gap.Subtract(binormal.Scale(2 * height));
        if (!atStart)
            gap = gap.Scale(-1);

        var uv = frame.SurfaceParameters;
        Span<Vector3d> derivatives = stackalloc Vector3d[9];
        rail.Face.Surface.EvaluateDerivatives(uv.X, uv.Y, order, derivatives, SplineKnotSide.Left, SplineKnotSide.Left);
        var (du, dv) = (derivatives[order], derivatives[0]);
        if (!SurfaceParameterDirections.TryResolveParameterDirection(du, dv, gap.Divide(length), out var uvStep) ||
            !uvStep.TryUnitize(out var direction))
            throw new ArithmeticException("The blend direction has no component in the boundary surface.");
        var (u, v) = (direction.X, direction.Y);
        var first = du.Scale(u).Add(dv.Scale(v));
        if (!first.TryNormalizeDirection(out var unit))
            throw new ArithmeticException("The blend boundary has a degenerate transverse tangent.");
        var second = order >= 2 ? derivatives[2 * order].Scale(u * u)
            .Add(derivatives[order + 1].Scale(2 * u * v)).Add(derivatives[1].Scale(v * v)) : default;
        var third = order == 3 ? derivatives[8].Scale(u * u * u).Add(derivatives[7].Scale(3 * u * u * v))
            .Add(derivatives[5].Scale(3 * u * v * v)).Add(derivatives[2].Scale(v * v * v)) : default;
        return (factor > 0 ? unit.Scale(length * factor) : first, second, third);
    }

    private static BSplineCurve CreateBlendSection(Point3d p, Point3d q, (Vector3d First, Vector3d Second, Vector3d Third) start,
        (Vector3d First, Vector3d Second, Vector3d Third) end, int order)
    {
        var degree = 2 * order + 1;
        var count = degree + 1;
        Span<Point3d> controls = stackalloc Point3d[8];
        Span<double> knots = stackalloc double[16];
        var half = count / 2;
        WriteEnd(controls[..half], p, start);
        WriteEnd(controls[half..count], q, (end.First.Scale(-1), end.Second, end.Third.Scale(-1)));
        controls[half..count].Reverse();
        knots[..count].Clear();
        knots[count..(2 * count)].Fill(1);
        return new(degree, controls[..count], knots[..(2 * count)]);

        void WriteEnd(Span<Point3d> points, Point3d position, (Vector3d First, Vector3d Second, Vector3d Third) jet)
        {
            var d1 = jet.First.Divide(degree);
            points[0] = position;
            points[1] = position.Along(d1, 1);
            if (order < 2)
                return;
            var d2 = jet.Second.Divide(degree * (degree - 1));
            points[2] = position.Along(d1, 2).Along(d2, 1);
            if (order == 3)
                points[3] = position.Along(d1, 3).Along(d2, 3).Along(jet.Third, 1d / (degree * (degree - 1) * (degree - 2)));
        }
    }

    private static double LocateBlendStation(BrepEdge edge, Point3d position, double fraction, double tolerance)
    {
        var parameter = edge.Interval.Evaluate(fraction);
        var reach = Math.Max(tolerance, 1e-12 * (1 + position.MaximumMagnitude));
        if (edge.Curve.Evaluate(parameter).OffsetFrom(position).Length <= reach)
            return parameter;

        // Rational forms of analytic curves can use a different parameter at the same point.
        var contacts = edge.Curve.SolvePoint(position, new(SingleResult: true, DistanceLimit: reach), edge.Interval);
        if (contacts.Length == 0)
            throw new ArithmeticException("The spline rail does not reach the source edge at a blend station.");
        return contacts[0].Parameters.Min;
    }
}
