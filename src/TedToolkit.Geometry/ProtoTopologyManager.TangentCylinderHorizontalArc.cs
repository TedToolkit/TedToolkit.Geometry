// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a horizontal circle against a box side already proved in contact (SolidCore #20421).

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private sealed record TangentCylinderHorizontalArc(PreparedFaceIntersection Section, double WallLiftBound, double CapLiftBound,
        BSplineCurve CapParameters);

    // The caller proves the circle/line contact band and identifies the actual held generator.
    // The endpoint of range selected by atStart must be the generator's authored wall U.
    // The opposite endpoint and any intermediate chart breaks continue to use the original wall row.
    private static TangentCylinderHorizontalArc? PrepareTangentCylinderHorizontalArc(
        (Brep Body, BrepFaceId Face) wall, (Brep Body, BrepFaceId Face) cap, Circle3d circle,
        double wallV, ParameterInterval range, bool atStart, Point3d generatorPoint, BrepVertexId capCorner,
        SurfaceBoundarySides capSide, double wallAllowance, double capAllowance, double classificationTolerance,
        CancellationToken cancellationToken, bool provedPositiveContact = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (capSide is not (SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU or SurfaceBoundarySides.MinimumV or
                SurfaceBoundarySides.MaximumV) ||
            !(wallAllowance > 0 && double.IsFinite(wallAllowance) && capAllowance > 0 && double.IsFinite(capAllowance) &&
              classificationTolerance > 0 && double.IsFinite(classificationTolerance) && range.HasBounds &&
              range.Length > 0 && double.IsFinite(range.Length)))
            return null;
        var wallFace = wall.Body.GetFace(wall.Face);
        var capFace = cap.Body.GetFace(cap.Face);
        var wallForm = wallFace.NurbsForm;
        var capForm = capFace.NurbsForm;
        if (wallFace.SurfaceLabel is not CylinderFaceLabel || wallFace.ProceduralBlend is not null ||
            !ReferenceEquals(wallFace.Surface, wallForm) || capFace.Plane is not { } plane ||
            capFace.ModeledDomain is not { } capDomain || capFace.Loops is not [var capLoop] ||
            capForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } ||
            !capForm.Weights.IsEmpty || capDomain != capForm.ActiveSurfaceBounds ||
            !capForm.KnotsU.SequenceEqual(new[] { capDomain.U.Min, capDomain.U.Min, capDomain.U.Max, capDomain.U.Max }) ||
            !capForm.KnotsV.SequenceEqual(new[] { capDomain.V.Min, capDomain.V.Min, capDomain.V.Max, capDomain.V.Max }) ||
            !ReferenceEquals(capFace.Surface, capForm) || !wallForm.ActiveSurfaceBounds.V.Contains(wallV))
            return null;
        var wallDomain = wallFace.ModeledDomain ?? wallForm.ActiveSurfaceBounds;
        if (!wallDomain.U.Contains(range.Min) || !wallDomain.U.Contains(range.Max) || !wallDomain.V.Contains(wallV))
            return null;

        var fixedU = capSide is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var lower = capSide is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var side = fixedU ? capDomain.U : capDomain.V;
        var sideValue = lower ? side.Min : side.Max;
        if (!ReadHeldCorner(out var cornerUv) || Coordinate(cornerUv) != sideValue)
            return null;

        var arc = wallForm.CreateIsoCurveAtV(wallV, range);
        if (arc is not { Degree: 2, IsClamped: true } || arc.Weights.IsEmpty ||
            new ParameterInterval(arc.DomainStart, arc.DomainEnd) != range ||
            ConicSectionForm.FromSpline(circle, arc) is not { } conic ||
            !HomogeneousBSplineCurve.MatchesConic(arc, circle.Frame, circle.Radius, circle.Radius))
            return null;
        foreach (var weight in arc.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return null;

        // A quadratic circular row has full degree multiplicity at its internal quarter joins.
        // Only the three controls of its first (or last) Bezier span can affect the local cap clamp.
        var knots = arc.Knots;
        if (arc.ControlPoints.Length > 3 && (atStart ? knots[3] != knots[4] : knots[^4] != knots[^5]))
            return null;
        var anchor = atStart ? 0 : arc.ControlPoints.Length - 1;
        var step = atStart ? 1 : -1;
        var inner = anchor + step;
        var offTheHead = anchor + 2 * step;
        if ((new RoundedVector3d(arc.ControlPoints[anchor]) - new RoundedVector3d(generatorPoint)).ScaledLength().High > wallAllowance)
            return null;

        var capPoints = new Point3d[arc.ControlPoints.Length];
        var planeOrigin = new RoundedVector3d(plane.Origin);
        var capU = new RoundedVector3d(plane.AxisU);
        var capV = new RoundedVector3d(plane.AxisV);
        var planeLift = 0d;
        for (var i = 0; i < capPoints.Length; i++)
        {
            var spatial = arc.ControlPoints[i];
            var uv = plane.GetParameters(spatial);
            if (i == anchor)
                uv = cornerUv;
            else if (i == inner && (lower ? Coordinate(uv) < sideValue : Coordinate(uv) > sideValue))
                uv = fixedU ? new(sideValue, uv.Y) : new(uv.X, sideValue);
            if (!capDomain.Contains(uv) || i == offTheHead &&
                !(capDomain.Min.X < uv.X && uv.X < capDomain.Max.X && capDomain.Min.Y < uv.Y && uv.Y < capDomain.Max.Y))
                return null;
            capPoints[i] = new(uv.X, uv.Y, 0);
            var lifted = planeOrigin + capU * uv.X + capV * uv.Y;
            planeLift = Math.Max(planeLift, (new RoundedVector3d(spatial) - lifted).ScaledLength().High);
        }

        // Positive weights and common knots make the spatial-minus-affine-lift controls a
        // convex rational combination. The first span departs the box corner through its interior.
        var debit = Brep.BoundEdgeTrimPlaneForm(plane, capForm);
        var capLift = ((Interval)planeLift).TightAdd(debit).High;
        if (!(capLift <= capAllowance))
            return null;
        var capUv = new BSplineCurve(2, capPoints, knots, arc.Weights);
        var wallUv = new BSplineCurve(1, [new(range.Min, wallV, 0), new(range.Max, wallV, 0)],
            [range.Min, range.Min, range.Max, range.Max]);
        if (!CurveGapQueries.TryBoundLiftGapInDomain(arc, wallUv, wallForm, wallDomain, range, wallAllowance,
                cancellationToken, out var wallLift, usePolynomialPieces: true) || !(wallLift <= wallAllowance))
            return null;

        PreparedFaceIntersection prepared;
        try
        {
            var first = new ProtoFaceTrace(wall.Body, wall.Face, new(wallForm, wallUv, wallDomain));
            var second = new ProtoFaceTrace(cap.Body, cap.Face, new(capForm, capUv, capDomain));
            prepared = provedPositiveContact
                ? PrepareProvedPositiveTangentFaceIntersection(arc, first, second, classificationTolerance, wallLift, capLift,
                    cancellationToken, conic)
                : PrepareFaceIntersection(arc, first, second, classificationTolerance, cancellationToken, conic);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
        var covered = range.Min;
        foreach (var piece in prepared.Pieces)
        {
            if (piece.Interval.Min != covered)
                return null;
            covered = piece.Interval.Max;
        }
        if (prepared.Pieces.Count == 0 || covered != range.Max)
            return null;
        var station = atStart ? prepared.Pieces[0].Start : prepared.Pieces[^1].End;
        return prepared.Contacts.TryGetValue(station, out var contact) && contact.Sources.Second.Witness.Vertex == capCorner
            ? new(prepared, wallLift, capLift, capUv) : null;

        double Coordinate(Point2d uv) => fixedU ? uv.X : uv.Y;

        bool ReadHeldCorner(out Point2d point)
        {
            point = default;
            var touches = 0;
            var faceLoop = cap.Body.GetLoop(capLoop);
            if (faceLoop.Edges.Length != 4 || faceLoop.TrimCount != 4)
                return false;
            foreach (var use in faceLoop.Edges)
            {
                var edge = cap.Body.GetEdge(use.Edge);
                var start = edge.StartVertex == capCorner;
                if (!start && edge.EndVertex != capCorner)
                    continue;
                if (start && edge.EndVertex == capCorner ||
                    use.ParameterCurve.DomainStart != edge.Interval.Min || use.ParameterCurve.DomainEnd != edge.Interval.Max)
                    return false;
                var uv = start ? use.ParameterCurve.Evaluate(edge.Interval.Min) :
                    use.ParameterCurve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                var value = new Point2d(uv.X, uv.Y);
                if (uv.Z != 0 || !capDomain.Contains(value) || touches > 0 && point != value)
                    return false;
                point = value;
                touches++;
            }
            return touches == 2 && (fixedU ? point.Y == capDomain.Min.Y || point.Y == capDomain.Max.Y :
                point.X == capDomain.Min.X || point.X == capDomain.Max.X);
        }
    }
}
