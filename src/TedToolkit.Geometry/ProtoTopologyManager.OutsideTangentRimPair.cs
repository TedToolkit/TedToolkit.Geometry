// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Reconciles the two lower-rim descriptions of a certified exterior tangent seam (#20421).

using Interval = TedToolkit.Geometry.RoundedInterval;
using FaceRef = (TedToolkit.Geometry.Brep Body, TedToolkit.Geometry.BrepFaceId Face);

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private sealed record OutsideTangentRimPair(PreparedFaceIntersection Wall, PreparedFaceIntersection CoincidentCap);

    // Build both owner descriptions together from the original cylinder rim and the same
    // authored box corner. The caller must match and replace the old pieces atomically.
    // The wall generator's original U and the complete remote arc clock survive.
    private static OutsideTangentRimPair? PrepareOutsideTangentRimPair(FaceRef wall, FaceRef cylinderCap, FaceRef boxCap,
        SurfaceIntersections.BoundedCylinderPlaneTangency tangent, BrepEdgeId cylinderRim, Circle3d circle,
        BrepEdgeId boxCapSide, BrepVertexId boxCorner, SurfaceBoundarySides boxBoundary,
        ParameterInterval range, bool atStart, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!ReferenceEquals(wall.Body, cylinderCap.Body) || ReferenceEquals(wall.Body, boxCap.Body) ||
            wall.Face == cylinderCap.Face || !(double.IsFinite(tolerance) && tolerance > 0) ||
            !(tangent.SignedInset.IsFinite && tangent.SignedInset.High < 0) ||
            tangent.Section.FirstParameters.ControlPoints is not [var bottom, var top] ||
            bottom.X != top.X || !(bottom.Y < top.Y) || (atStart ? range.Min : range.Max) != bottom.X ||
            !ReadSingleFaceUse(wall.Body, wall.Face, cylinderRim, out _) ||
            !ReadSingleFaceUse(cylinderCap.Body, cylinderCap.Face, cylinderRim, out _) ||
            wall.Body.GetRadialEdgeUses(cylinderRim) is not [var a, var b] ||
            !((a.Face == wall.Face && b.Face == cylinderCap.Face) || (a.Face == cylinderCap.Face && b.Face == wall.Face)) ||
            !ReadSingleFaceUse(boxCap.Body, boxCap.Face, boxCapSide, out _))
            return null;

        var rim = wall.Body.GetEdge(cylinderRim);
        var side = boxCap.Body.GetEdge(boxCapSide);
        var corner = boxCap.Body.GetVertex(boxCorner);
        if (!rim.Interval.Contains(range.Min) || !rim.Interval.Contains(range.Max) ||
            (side.StartVertex == boxCorner) == (side.EndVertex == boxCorner) ||
            BrepCurveGeometry.ReadExactAffineSpline(side.Curve, side.Interval) is not { Degree: 1, ControlPoints.Length: 2 } sideLine)
            return null;
        var generator = tangent.Carrier.Start;
        var heldEnd = side.StartVertex == boxCorner ? sideLine.ControlPoints[0] : sideLine.ControlPoints[1];
        var heldFar = side.StartVertex == boxCorner ? sideLine.ControlPoints[1] : sideLine.ControlPoints[0];
        var scale = Math.Max(generator.MaximumMagnitude, heldFar.MaximumMagnitude);
        var accuracy = Math.BitIncrement(CertifiedGeometry.Gamma(512) * scale);
        var bound = Limit(Limit(Limit(Limit(tolerance, boxCap.Body.Tolerance),
            boxCap.Body.GetFace(boxCap.Face).Tolerance), side.Tolerance), corner.Tolerance);
        if (!(accuracy > 0 && accuracy <= tolerance / 128 && bound > 0 &&
            tangent.SignedInset.High < -accuracy && tangent.SignedInset.Magnitude <= bound) ||
            !CurveGapQueries.TryBoundPointDistance(corner.Point, heldEnd, out var endGap) || endGap > accuracy ||
            !heldFar.OffsetFrom(heldEnd).TryGetLengthAndDirection(out var length, out var direction))
            return null;
        var displacement = new RoundedVector3d(generator) - new RoundedVector3d(heldEnd);
        var along = displacement.Dot(new RoundedVector3d(direction));
        if (!(along.Low > accuracy && along.High < length - accuracy) ||
            displacement.Cross(new RoundedVector3d(direction)).ScaledLength().High > accuracy ||
            displacement.ScaledLength().High > bound)
            return null;

        var wallAllowance = Math.Min(tolerance / 4, Limit(Limit(wall.Body.Tolerance,
            wall.Body.GetFace(wall.Face).Tolerance), rim.Tolerance));
        if (PrepareTangentCylinderHorizontalArc(wall, boxCap, circle, bottom.Y, range, atStart,
                generator, boxCorner, boxBoundary, wallAllowance, bound, tolerance, cancellationToken) is not { } rebuilt ||
            rebuilt.Section.Curve is not BSplineCurve spline ||
            rebuilt.Section.SecondTrim is not ICurve3d boxTrace ||
            !rim.Curve.TryBoundCorrespondenceGap(range, spline, range, out var rimGap, cancellationToken: cancellationToken) ||
            !(rimGap <= wallAllowance) || !ReadRim(rebuilt.Section, out var wallPiece))
            return null;

        var cap = cylinderCap.Body.GetFace(cylinderCap.Face);
        var form = cap.NurbsForm;
        var capPlane = cap.Plane ?? cylinderCap.Body.TryReadBooleanCylinderCapPlane(cylinderCap.Face, tolerance, cancellationToken);
        var capDomain = cap.ModeledDomain ?? form.ActiveSurfaceBounds;
        if (capPlane is null || !ReferenceEquals(form, cap.Surface) || capDomain != form.ActiveSurfaceBounds ||
            form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            !form.KnotsU.SequenceEqual(new[] { capDomain.U.Min, capDomain.U.Min, capDomain.U.Max, capDomain.U.Max }) ||
            !form.KnotsV.SequenceEqual(new[] { capDomain.V.Min, capDomain.V.Min, capDomain.V.Max, capDomain.V.Max }))
            return null;

        var origin = new RoundedVector3d(capPlane.Origin);
        var axisU = new RoundedVector3d(capPlane.AxisU);
        var axisV = new RoundedVector3d(capPlane.AxisV);
        var controls = new Point3d[spline.ControlPoints.Length];
        var capLift = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var point = spline.ControlPoints[i];
            var uv = capDomain.Clamp(capPlane.GetParameters(point));
            controls[i] = new(uv.X, uv.Y, 0);
            var gap = (new RoundedVector3d(point) - (origin + axisU * uv.X + axisV * uv.Y)).ScaledLength().High;
            capLift = Math.Max(capLift, gap);
        }

        var capAllowance = Math.Min(wallAllowance, Limit(cylinderCap.Body.Tolerance, cap.Tolerance));
        if (!(((Interval)capLift).TightAdd(Brep.BoundEdgeTrimPlaneForm(capPlane, form)).High <= capAllowance))
            return null;
        var capUv = new BSplineCurve(spline.Degree, controls, spline.Knots, spline.Weights);
        var boxFace = boxCap.Body.GetFace(boxCap.Face);
        var boxUv = BrepCurveGeometry.ToBoundedSpline(boxTrace, range, tolerance);
        var boxDomain = boxFace.ModeledDomain ?? boxFace.NurbsForm.ActiveSurfaceBounds;
        var coincident = PrepareFaceIntersection(spline,
            new(cylinderCap.Body, cylinderCap.Face, new(form, capUv, capDomain)),
            new(boxCap.Body, boxCap.Face, new(boxFace.Surface, boxUv, boxDomain)),
            tolerance, cancellationToken, rebuilt.Section.Conic);
        return ReadRim(coincident, out var capPiece) && wallPiece.Sources.IsSameAs(capPiece.Sources)
            ? new(rebuilt.Section, coincident)
            : null;

        bool ReadRim(PreparedFaceIntersection section, out PreparedFaceEdge piece)
        {
            piece = default;
            if (section.Pieces is not [var run] || run.Interval != range ||
                run.Sources.First.Witness.Edge != cylinderRim || !run.Sources.Second.IsOnFace)
                return false;
            var station = atStart ? run.Start : run.End;
            if (!section.Contacts.TryGetValue(station, out var contact) ||
                contact.Sources.First.Witness.Edge != cylinderRim || contact.Sources.Second.Witness.Vertex != boxCorner)
                return false;
            piece = run;
            return true;
        }

        static double Limit(double current, double zone) => zone > 0 ? Math.Min(current, zone) : current;
    }
}
