// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plan, one, fits, leaving_tangent and line_distance in solidcore/src/blend/run_out.rs.

namespace TedToolkit.Geometry;

/// <summary>The sizing rule for a blend run-out.</summary>
public enum BrepBlendRunOutKind
{
    /// <summary>The equal setback measured into both wedge faces.</summary>
    Chamfer,
    /// <summary>The constant radius across the entire selected edge.</summary>
    Round,
}

/// <summary>A section in the plan's local XY plane, whose origin is the guide edge.</summary>
public abstract record BrepBlendRunOutSection
{
    private BrepBlendRunOutSection() { }

    /// <summary>A counterclockwise triangle from the origin through both contacts.</summary>
    /// <param name="FirstContact">The contact on the first face, along positive X.</param>
    /// <param name="SecondContact">The contact on the second face.</param>
    public sealed record Triangle(Point2d FirstContact, Point2d SecondContact) : BrepBlendRunOutSection;

    /// <summary>An arc from the first to the second contact, closed through the three backing points in order.</summary>
    /// <param name="FirstContact">The contact on the first face, along positive X.</param>
    /// <param name="SecondContact">The contact on the second face.</param>
    /// <param name="Center">The center of the arc.</param>
    /// <param name="Radius">The radius of the arc in model units.</param>
    /// <param name="StartRadians">The angle of the first contact about the center, measured from local positive X.</param>
    /// <param name="SweepRadians">The signed angular turn from the first to the second contact.</param>
    /// <param name="BehindSecond">The backing point beyond the second contact.</param>
    /// <param name="BehindCorner">The backing point beyond both faces near their common edge.</param>
    /// <param name="BehindFirst">The backing point beyond the first contact.</param>
    public sealed record Round(Point2d FirstContact, Point2d SecondContact, Point2d Center, double Radius,
        double StartRadians, double SweepRadians, Point2d BehindSecond, Point2d BehindCorner, Point2d BehindFirst)
        : BrepBlendRunOutSection;
}

/// <summary>The geometry needed to carry a blend section past both ends of a straight edge.</summary>
/// <param name="Edge">The selected edge ID in the source B-rep.</param>
/// <param name="Frame">The frame from the intrinsic edge start, with Z along the guide and X into the first face.</param>
/// <param name="Section">The profile in the frame's local XY plane.</param>
/// <param name="From">The lower prism station in model units along Z from the frame origin.</param>
/// <param name="To">The upper prism station in model units along Z from the frame origin.</param>
/// <param name="Inside">A point halfway from the guide midpoint to the new blend boundary.</param>
/// <param name="FacePoint">A point on the intended blend boundary at the guide midpoint.</param>
/// <param name="IsConcave">Whether the planned section fills a concave edge.</param>
/// <param name="FirstBack">A witness on the first face at one percent of the reach from the guide midpoint.</param>
/// <param name="SecondBack">A witness on the second face at one percent of the reach from the guide midpoint.</param>
/// <param name="Reach">The contact setback on both faces in model units.</param>
/// <param name="Tolerance">The model-space witness tolerance used for the contact checks.</param>
public sealed partial record BrepBlendRunOutPlan(BrepEdgeId Edge, Frame3d Frame, BrepBlendRunOutSection Section, double From, double To,
    Point3d Inside, Point3d FacePoint, bool IsConcave, Point3d FirstBack, Point3d SecondBack, double Reach, double Tolerance);

public sealed partial class Brep
{
    private const int BlendRunOutContactSteps = 16;
    private const double BlendRunOutTangentCosine = .99996;

    /// <summary>Plans independent blend sections for straight material edges ending on curved faces.</summary>
    /// <param name="edges">The selected edge IDs in this snapshot.</param>
    /// <param name="kind">The blend family shared by the selection.</param>
    /// <param name="sizes">One finite positive equal setback or round radius per edge, in selection order.</param>
    /// <param name="plans">The complete plan in selection order on success, or an empty array on refusal.</param>
    /// <param name="cancellationToken">Cancels topology and contact-band queries.</param>
    /// <returns>True when every edge has a curved end, admits both contact lines, and has room for an independent prism.</returns>
    /// <remarks>The contact lines are checked at seventeen stations between setbacks from the guide ends.
    /// A short guide uses its midpoint. The plan rejects tangent continuations and intersecting section reaches.
    /// Prism stations and witness tolerances use the diagonal of the body bounds with local tolerance padding.
    /// Managed snapshots compute this enclosure from their geometry. Planning leaves the B-rep untouched.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID is outside this snapshot.</exception>
    /// <exception cref="ArithmeticException">A required geometric query exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryPlanBlendRunOut(ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind, ReadOnlySpan<double> sizes,
        out BrepBlendRunOutPlan[] plans, CancellationToken cancellationToken = default)
    {
        plans = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (edges.IsEmpty || edges.Length != sizes.Length || kind is not (BrepBlendRunOutKind.Chamfer or BrepBlendRunOutKind.Round))
            return false;

        var size = ReadBlendRunOutBounds(cancellationToken).Size.Length;
        if (!(size > 0 && double.IsFinite(size)))
            return false;
        var tolerance = Math.Max(size * 1e-9, 1e-9);
        var wedges = new BrepStraightWedge[edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryGetStraightWedge(edges[i], out wedges[i]))
                return false;
        }

        var facesAtVertex = ReadDogboneFacesAtVertices(cancellationToken);
        var edgesAtVertex = ReadDogboneEdgesAtVertices(cancellationToken);
        var candidates = new BrepBlendRunOutPlan[wedges.Length];
        for (var i = 0; i < wedges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (CreateBlendRunOut(wedges[i], kind, sizes[i], size, tolerance) is not { } candidate ||
                !FitsBlendRunOut(wedges[i], candidate.Reach, tolerance, facesAtVertex, edgesAtVertex, cancellationToken))
                return false;
            candidates[i] = candidate;
        }

        for (var i = 0; i < wedges.Length; i++)
        {
            for (var j = i + 1; j < wedges.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var apart = BlendRunOutLineDistance(wedges[i], wedges[j]);
                if (!(apart > candidates[i].Reach + candidates[j].Reach + tolerance))
                    return false;
            }
        }

        plans = candidates;
        return true;
    }

    private Bounds3d ReadBlendRunOutBounds(CancellationToken cancellationToken)
    {
        var bounds = Bounds3d.Empty;
        var vertexBounds = new Bounds3d[_vertices.Length];
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = _vertices[i];
            vertexBounds[i] = PadBounds(new Bounds3d(vertex.Point), vertex.Tolerance);
            bounds = bounds.Union(vertexBounds[i]);
        }

        var tightEdgeBounds = new Bounds3d?[_edges.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.Curve is not null)
                bounds = bounds.Union(PadBounds(GetEdgeBounds(new(i)), edge.Tolerance));
        }

        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var zone = GetFaceGapTolerance(face);
            var surface = face.Surface;
            // For a linearly parameterized face the native loose box uses its padded boundary.
            // The body applies the face's own zone after that boundary box is measured.
            var faceBounds = surface.DegreeU == 1 || surface.DegreeV == 1
                ? ReadBlendRunOutFaceBoundary(face)
                : GetFaceBounds(face, tight: false, modelTolerance: zone);
            bounds = bounds.Union(PadBounds(faceBounds, zone));
        }
        return bounds;

        Bounds3d ReadBlendRunOutFaceBoundary(BrepFace face)
        {
            var (vertices, edges) = GetFaceBoundary(face);
            var boundary = Bounds3d.Empty;
            foreach (var vertex in vertices)
                boundary = boundary.Union(vertexBounds[vertex.Index]);
            foreach (var id in edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (tightEdgeBounds[id.Index] is not { } edgeBox)
                {
                    var edge = _edges[id.Index];
                    edgeBox = edge.Curve is null ? Bounds3d.Empty :
                        PadBounds(BrepCurveGeometry.GetBounds(edge, tight: true, Bounds3d.Empty), edge.Tolerance);
                    tightEdgeBounds[id.Index] = edgeBox;
                }
                boundary = boundary.Union(edgeBox);
            }
            return boundary;
        }
    }

    private static BrepBlendRunOutPlan? CreateBlendRunOut(BrepStraightWedge wedge, BrepBlendRunOutKind kind, double amount,
        double size, double tolerance)
    {
        if (!(amount > 0 && double.IsFinite(amount)))
            return null;

        var first = wedge.First.Into;
        var second = wedge.Second.Into;
        if (wedge.Along.Dot(first.Cross(second)) < 0)
            (first, second) = (second, first);
        var y = wedge.Along.Cross(first);
        var directions = first.Add(second);
        if (!directions.TryGetLengthAndDirection(out var bisectorLength, out var bisector) ||
            !Frame3d.TryReadOrthonormalAxes(wedge.Start, first, y, out var frame))
            return null;

        var cosine = second.Dot(first);
        var sine = second.Dot(y);
        BrepBlendRunOutSection section;
        double reach, faceDistance;
        if (kind == BrepBlendRunOutKind.Chamfer)
        {
            reach = amount;
            faceDistance = bisectorLength * (amount * .5);
            section = new BrepBlendRunOutSection.Triangle(new(amount, 0), new(amount * cosine, amount * sine));
        }
        else
        {
            var half = .5 * Math.Acos(Math.Clamp(cosine, -1, 1));
            var sinHalf = Math.Sin(half);
            var tanHalf = Math.Tan(half);
            if (!(sinHalf > 1e-9 && tanHalf > 1e-9))
                return null;
            // The inward face rays have local directions (1, 0) and (cosine, sine).
            // The circle center is one radius off the first ray and projects onto it at the setback.
            // Equivalent cotangent half-angle forms keep the denominator away from cancellation.
            reach = amount * (cosine >= 0 ? (1 + cosine) / sine : sine / (1 - cosine));
            var centerDistance = amount / sinHalf;
            faceDistance = centerDistance - amount;
            if (!double.IsFinite(reach) || !double.IsFinite(centerDistance))
                return null;

            var center = new Point2d(reach, amount);
            var contact0 = new Point2d(reach, 0);
            var contact1 = new Point2d(reach * cosine, reach * sine);
            // The outward contact radii point along (0, -1) and (-sine, cosine).
            const double start = -Math.PI / 2;
            var sweep = -Math.Atan2(sine, -cosine);

            var strip = reach * .1;
            var secondNormalOffset = new Vector2d(-sine * strip, cosine * strip);
            var behindSecond = contact1.Along(secondNormalOffset, 1);
            var behindCorner = new Point2d(secondNormalOffset.X, secondNormalOffset.Y - strip);
            var behindFirst = new Point2d(reach, -strip);
            if (!behindSecond.IsFinite || !behindCorner.IsFinite || !behindFirst.IsFinite || !center.IsFinite || !double.IsFinite(sweep))
                return null;
            section = new BrepBlendRunOutSection.Round(contact0, contact1, center, amount, start, sweep,
                behindSecond, behindCorner, behindFirst);
        }

        var length = wedge.End.OffsetFrom(wedge.Start).Length;
        var past = size + length + reach;
        var to = length + past;
        if (!(faceDistance > 0 && double.IsFinite(faceDistance) && reach > 0 && double.IsFinite(to)))
            return null;
        var midpoint = wedge.Start.Midpoint(wedge.End);
        var inside = midpoint.Along(bisector, faceDistance * .5);
        var facePoint = midpoint.Along(bisector, faceDistance);
        var firstBack = midpoint.Along(first, reach * .01);
        var secondBack = midpoint.Along(second, reach * .01);
        if (!inside.IsFinite || !facePoint.IsFinite || !firstBack.IsFinite || !secondBack.IsFinite)
            return null;

        return new(wedge.Edge, frame, section, -past, to, inside, facePoint, wedge.IsConcave, firstBack, secondBack, reach, tolerance);
    }

    private bool FitsBlendRunOut(BrepStraightWedge wedge, double reach, double tolerance, List<BrepFaceId>?[] facesAtVertex,
        List<BrepEdgeId>?[] edgesAtVertex, CancellationToken cancellationToken)
    {
        if (!HasCurvedEnd(wedge.StartVertex) && !HasCurvedEnd(wedge.EndVertex))
            return false;
        if (ContinuesTangentially(wedge.StartVertex, wedge.Along.Scale(-1)) || ContinuesTangentially(wedge.EndVertex, wedge.Along))
            return false;

        var length = wedge.End.OffsetFrom(wedge.Start).Length;
        var inset = Math.Min(reach, length * .5);
        return FitsBand(wedge.First) && FitsBand(wedge.Second);

        bool HasCurvedEnd(BrepVertexId vertex)
        {
            foreach (var face in facesAtVertex[vertex.Index] ?? [])
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (face != wedge.First.Face && face != wedge.Second.Face && !IsPlanarSupport(face, tolerance))
                    return true;
            }
            return false;
        }

        bool ContinuesTangentially(BrepVertexId vertex, Vector3d direction)
        {
            foreach (var id in edgesAtVertex[vertex.Index] ?? [])
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (id != wedge.Edge && ReadBlendRunOutLeavingTangent(GetEdge(id), vertex) is { } leaving &&
                    leaving.Dot(direction) >= BlendRunOutTangentCosine)
                    return true;
            }
            return false;
        }

        bool FitsBand(BrepStraightWedgeSide side)
        {
            var support = GetFace(side.Face).Surface;
            var probe = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, tolerance, SingleResult: true);
            for (var i = 0; i <= BlendRunOutContactSteps; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var station = inset + (length - 2 * inset) * (i / (double)BlendRunOutContactSteps);
                var point = wedge.Start.Along(wedge.Along, station).Along(side.Into, reach);
                if (!point.IsFinite || ClosestPointOnFace(side.Face, point, tolerance) is not { } witness || !(witness.Distance <= tolerance))
                    return false;
                // A topological edge or vertex witness alone does not establish contact with the support.
                if (!witness.Face.HasValue && support.SolvePoint(point, probe).Length == 0)
                    return false;
            }
            return true;
        }
    }

    private static Vector3d? ReadBlendRunOutLeavingTangent(BrepEdge edge, BrepVertexId vertex)
    {
        if (edge.Curve is null)
            return null;
        var atStart = edge.StartVertex == vertex;
        var parameter = atStart ? edge.Interval.Min : edge.Interval.Max;
        // SolidCore evaluates the left limit even at the lower bound of a trimmed edge.
        // Analytic lines and arcs still evaluate their carriers at the authored parameter.
        var derivative = edge.Curve switch
        {
            BSplineCurve spline => spline.EvaluateWithDerivative(Math.Clamp(parameter, spline.DomainStart, spline.DomainEnd),
                SplineKnotSide.Left).Derivative,
            HermiteCurve3d hermite => ReadBlendRunOutHermiteDerivative(hermite, parameter),
            _ => edge.Curve.EvaluateJet(parameter, SplineKnotSide.Left).FirstDerivative,
        };
        return derivative.TryGetLengthAndDirection(out var length, out var tangent) && double.IsFinite(length) && length > Line3d.EffectiveZero
            ? tangent.Scale(atStart ? 1 : -1) : null;
    }

    private static Vector3d ReadBlendRunOutHermiteDerivative(HermiteCurve3d curve, double parameter)
    {
        var jet = curve.EvaluateJet(parameter, SplineKnotSide.Left);
        var minimumSpeed = 1.1 * Line3d.EffectiveZero * (1 + jet.Position.MaximumMagnitude);
        if (jet.FirstDerivative.Length < minimumSpeed &&
            jet.SecondDerivative.TryGetLengthAndDirection(out var speed, out var direction) && speed > minimumSpeed)
            return direction.Scale(parameter > .5 ? -minimumSpeed : minimumSpeed);
        return jet.FirstDerivative;
    }

    private static double BlendRunOutLineDistance(BrepStraightWedge first, BrepStraightWedge second)
    {
        var between = second.Start.OffsetFrom(first.Start);
        var normal = first.Along.Cross(second.Along);
        var length = normal.Length;
        return length > 1e-12 ? Math.Abs(between.Dot(normal) / length) :
            between.Subtract(first.Along.Scale(between.Dot(first.Along))).Length;
    }
}
