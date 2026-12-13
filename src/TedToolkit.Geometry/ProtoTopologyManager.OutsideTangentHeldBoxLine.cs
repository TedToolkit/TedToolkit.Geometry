// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Preserves a proved exterior tangent seam's held affine box-side clock (#20421).

using Interval = TedToolkit.Geometry.RoundedInterval;
using FaceRef = (TedToolkit.Geometry.Brep Body, TedToolkit.Geometry.BrepFaceId Face);

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    // The caller has already proved the signed exterior tangency and chosen the native
    // held corner. This constructs the line's paired witnesses on one actual box face.
    // For the bottom diameter invoke it for each of the two box faces sharing that edge.
    private static PreparedFaceIntersection? PrepareOutsideTangentHeldBoxLine(FaceRef support, FaceRef boxFace,
        ICurve3d curve, ICurve3d supportTrim, ParameterInterval range, BrepEdgeId heldEdge,
        BrepVertexId startCorner, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (ReferenceEquals(support.Body, boxFace.Body) || !(double.IsFinite(tolerance) && tolerance > 0) ||
            !ReadSingleFaceUse(boxFace.Body, boxFace.Face, heldEdge, out var occurrence) ||
            BrepCurveGeometry.ReadExactAffineSpline(curve, range) is not { Degree: 1, ControlPoints.Length: 2 } source ||
            !source.Weights.IsEmpty && !(source.Weights is [var a, var b] && a == b && a > 0 && double.IsFinite(a)))
            return null;

        var box = boxFace.Body;
        var face = box.GetFace(boxFace.Face);
        var edge = box.GetEdge(heldEdge);
        if (edge.StartVertex is not { } first || edge.EndVertex is not { } last || first == last ||
            first != startCorner && last != startCorner || edge.CurveLabel is not null || edge.MassAttribute is not null ||
            face.Plane is not { } plane || face.ModeledDomain is not { } domain || !ReferenceEquals(face.Surface, face.NurbsForm) ||
            face.NurbsForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } form ||
            form.ActiveSurfaceBounds != domain ||
            !form.KnotsU.SequenceEqual(new[] { domain.U.Min, domain.U.Min, domain.U.Max, domain.U.Max }) ||
            !form.KnotsV.SequenceEqual(new[] { domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max }) ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } carrier)
            return null;

        var use = box.GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
        if (BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, edge.Interval) is not
                { Degree: 1, ControlPoints.Length: 2 } original ||
            !original.Weights.IsEmpty && !(original.Weights is [var l, var r] && l == r && l > 0 && double.IsFinite(l)) ||
            !carrier.Weights.IsEmpty && !(carrier.Weights is [var m, var n] && m == n && m > 0 && double.IsFinite(m)))
            return null;
        var forward = first == startCorner;
        var endCorner = forward ? last : first;
        var start = box.GetVertex(startCorner);
        var end = box.GetVertex(endCorner);
        if (start.MassAttribute is not null || end.MassAttribute is not null)
            return null;

        var boxLimit = Limit(Limit(Limit(Limit(Limit(tolerance, box.Tolerance), face.Tolerance), edge.Tolerance),
            start.Tolerance), end.Tolerance);
        var capDebit = Brep.BoundEdgeTrimPlaneForm(plane, form);
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var x = original.ControlPoints[forward ? 0 : 1];
        var y = original.ControlPoints[forward ? 1 : 0];
        if (x.Z != 0 || y.Z != 0 || !domain.Contains(new Point2d(x.X, x.Y)) ||
            !domain.Contains(new Point2d(y.X, y.Y)) ||
            !Fits(0, forward ? 0 : 1, x, start.Point) || !Fits(1, forward ? 1 : 0, y, end.Point))
            return null;

        // Each difference is affine in the same clock, so the endpoint hull bounds
        // the source-to-pcurve lift and the source-to-held-edge correspondence throughout.
        var heldTrim = new BSplineCurve(1, [x, y], [range.Min, range.Min, range.Max, range.Max]);
        var other = support.Body.GetFace(support.Face);
        var otherDomain = other.ModeledDomain ?? other.Surface.ActiveSurfaceBounds;
        if (BrepCurveGeometry.ReadExactAffineSpline(supportTrim, range) is not { } trimmedSupport)
            return null;
        var sourceInClock = new ParameterInterval(source.DomainStart, source.DomainEnd) == range
            ? source : source.Reparameterize(range);
        if (new ParameterInterval(trimmedSupport.DomainStart, trimmedSupport.DomainEnd) != range)
            trimmedSupport = trimmedSupport.Reparameterize(range);
        var otherLimit = Limit(Limit(tolerance, support.Body.Tolerance), other.Tolerance);
        if (!CurveGapQueries.TryBoundLiftGapInDomain(sourceInClock, trimmedSupport, other.Surface, otherDomain, range, otherLimit,
                cancellationToken, out var otherLift, usePolynomialPieces: true) || !(otherLift <= otherLimit))
            return null;

        var rebuilt = PrepareFaceIntersection(curve, new(support.Body, support.Face, new(other.Surface, trimmedSupport, otherDomain)),
            new(box, boxFace.Face, new(form, heldTrim, domain)), tolerance, cancellationToken);
        if (rebuilt.Pieces is not [var piece] || piece.Interval != range || piece.Sources.Second.Witness.Edge != heldEdge ||
            !rebuilt.Contacts.TryGetValue(piece.Start, out var startContact) ||
            !rebuilt.Contacts.TryGetValue(piece.End, out var endContact) ||
            startContact.Sources.Second.Witness.Vertex != startCorner || endContact.Sources.Second.Witness.Vertex != endCorner)
            return null;
        return rebuilt;

        bool Fits(int sourceIndex, int heldIndex, Point3d uv, Point3d vertex)
        {
            var position = new RoundedVector3d(source.ControlPoints[sourceIndex]);
            var lifted = origin + axisU * uv.X + axisV * uv.Y;
            var held = new RoundedVector3d(carrier.ControlPoints[heldIndex]);
            var lift = (position - lifted).ScaledLength().High;
            return ((Interval)lift).TightAdd(capDebit).High <= boxLimit &&
                (position - held).ScaledLength().High <= boxLimit &&
                (position - new RoundedVector3d(vertex)).ScaledLength().High <= boxLimit;
        }

        static double Limit(double current, double zone) => zone > 0 ? Math.Min(current, zone) : current;
    }
}
