// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write.rs::{edge, carried, named_interval}.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private static NamedConicCandidate? TryWriteNamedCircle(EdgeRecord edge, Coordinate3 firstVertex, Coordinate3 lastVertex,
        double bodyTolerance, string id, JsonObject edgeCarrier, JsonObject curveRow, bool storedRim)
    {
        // Restrict the recognition work to the radial enclosure's 4096-cell budget.
        const int quadraticControlLimit = 4096 + 2;
        if (edge.CurveLabel is not CircleRecord label || !(label.Radius > 0 && double.IsFinite(label.Radius)))
            return null;

        try
        {
            BSplineCurve form;
            if (edge.Curve is SplineCurveRecord { Degree: 2 } spline && !spline.Weights.IsDefaultOrEmpty &&
                spline.Controls.Length <= quadraticControlLimit)
                form = (BSplineCurve)BrepConverter.ReadCurve(spline);
            else if (storedRim && edge.Curve is HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: 9 } stored)
            {
                // STEP's WithAnalyticEdgeForm stores the original weighted quarters.
                // Prove the entire authored carrier before projecting the positive
                // controls for the plane, radial and endpoint bounds below.
                var raw = (HomogeneousBSplineCurve)BrepConverter.ReadCurve(stored);
                var chart = ReadFrame(label.Center, label.XAxis, label.YAxis);
                if (raw.DomainStart != edge.Start || raw.DomainEnd != edge.End ||
                    !HomogeneousBSplineCurve.TryMeasureConicSweep(raw, chart, label.Radius, label.Radius, out var turn) ||
                    !(turn >= SurfaceSplineForm.WholeTurn && turn <= SurfaceSplineForm.MaximumSingleTurn) ||
                    !raw.TryToBSplineCurve(out var projected))
                    return null;
                form = projected;
            }
            else
                return null;

            var domain = new ParameterInterval(form.DomainStart, form.DomainEnd);
            var range = new ParameterInterval(edge.Start, edge.End);
            if (!(range.Length > 0 && domain.Min <= range.Min && range.Max <= domain.Max))
                return null;

            var writtenFrame = ReadFrame(label.Center, label.XAxis, label.YAxis);
            var axis = writtenFrame.ZAxis;
            var x = writtenFrame.XAxis;
            if (!Frame3d.TryReadOrthonormalAxes(writtenFrame.Origin, x, axis.Cross(x), out var frame))
                return null;

            var radius = label.Radius;
            // Leave room for independently bounded locus, endpoints, and the retained UV lift.
            // The reader clamps the regional face floor to this range. Larger edge and face
            // allowances are immaterial to this lower bound on the readable tolerance.
            var readableTolerance = Math.Clamp(bodyTolerance, 1e-7, 1);
            var fit = Math.Min(readableTolerance / 8, radius / 1024);
            var scale = Math.Max(radius, frame.Origin.MaximumMagnitude);
            foreach (var point in form.ControlPoints)
                scale = Math.Max(scale, point.MaximumMagnitude);
            var modelRoundoff = ((RoundedInterval)scale).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(16))).High;
            if (!(modelRoundoff < fit))
                return null;

            var band = BSplineSurface.CreateRuledBand(form, form);
            var selectedBand = new Bounds2d(band.ActiveSurfaceBounds.U, range);
            var circlePlane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
            if (!band.IsWithinStripSupport(selectedBand, circlePlane, modelRoundoff, fit, default) ||
                !band.IsWithinStripSupport(selectedBand, new CylinderSurface3d(frame, radius), modelRoundoff, fit, default))
                return null;

            var selected = range == domain ? form : form.Extract(range);
            if (!HomogeneousBSplineCurve.TryMeasureConicSweep(selected, frame, radius, radius, out var sweep))
                return null;

            // Named circle limits are in the vertex chart. The spline sweep chooses the continuous turn.
            var firstPoint = Read(firstVertex);
            var lastPoint = Read(lastVertex);
            var firstAngle = ReadAngle(firstPoint, frame);
            var lastAngle = ReadAngle(lastPoint, frame);
            var closed = edge.StartVertex == edge.EndVertex;
            lastAngle = closed ? firstAngle + Math.Tau : lastAngle + Math.Tau *
                Math.Round((firstAngle + sweep - lastAngle) / Math.Tau, MidpointRounding.AwayFromZero);
            var sweepGap = ((RoundedInterval)lastAngle).TightSubtract(firstAngle).TightSubtract(sweep).TightMultiply(radius);
            if (!(lastAngle > firstAngle && (closed || lastAngle - firstAngle < Math.Tau) && sweepGap.Magnitude <= fit))
                return null;

            var geometry = new JsonObject
            {
                ["kind"] = "circle", ["center"] = Coordinate(label.Center), ["axis"] = Coordinate(Write(axis)),
                ["ref_direction"] = Coordinate(Write(x)), ["radius"] = radius,
            };
            var (_, first, last) = WriteConic(geometry, edge with { Start = firstAngle, End = lastAngle }, 0, radius, fit);
            var circle = new Circle3d(frame, radius);
            if (!MatchesEndpoint(form, range.Min, circle.Evaluate(first), firstPoint, modelRoundoff, fit) ||
                !MatchesEndpoint(form, range.Max, circle.Evaluate(last), lastPoint, modelRoundoff, fit))
                return null;

            return new(new(id, first, last), circle, frame, radius, radius, form, fit, readableTolerance / 4, geometry, edgeCarrier, curveRow);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        static double ReadAngle(Point3d point, Frame3d frame)
        {
            var radial = point.OffsetFrom(frame.Origin);
            return Math.Atan2(radial.Dot(frame.YAxis), radial.Dot(frame.XAxis));
        }

        static bool MatchesEndpoint(BSplineCurve form, double parameter, Point3d output, Point3d vertex,
            double roundoff, double fit)
        {
            var gap = (new RoundedVector3d(output) - new RoundedVector3d(vertex)).ScaledLength().TightAdd(roundoff);
            return gap.High <= fit && form.TryBoundDistanceToPoint(new(parameter), output, out var onForm) &&
                ((RoundedInterval)onForm).TightAdd(roundoff).High <= fit;
        }
    }

    private sealed partial class NamedConicCandidate(WrittenEdge range, ICurve3d conic, Frame3d conicFrame, double xRadius, double yRadius,
        BSplineCurve form, double fit, double refitTolerance, JsonObject geometry, JsonObject edgeCarrier, JsonObject curveRow)
    {
        internal bool AcceptsCoedge(Frame3d? planeFrame, TrimRecord? trim, JsonObject? pcurve, WrittenEdge carrier, bool reversed)
        {
            if (planeFrame is not { } plane || trim is null || pcurve is null)
                return false;

            var rawKnots = trim.ParameterCurve switch
            {
                SplineCurveRecord spline => spline.Knots,
                SplineCurve2dRecord spline => spline.Knots,
                HomogeneousSplineCurve2dRecord spline => spline.Knots,
                _ => default,
            };
            if (rawKnots.IsDefaultOrEmpty || !rawKnots.AsSpan().SequenceEqual(form.Knots) ||
                pcurve["degree"]!.GetValue<int>() != form.Degree ||
                pcurve["poles"]!["form"]!.GetValue<string>() != "rational")
                return false;

            var rawRange = trim.ParameterInterval ?? new(rawKnots[form.Degree], rawKnots[form.ControlPoints.Length]);
            if (rawRange.Start != carrier.First || rawRange.End != carrier.Last)
                return false;

            var origin = new RoundedVector3d(plane.Origin);
            var u = new RoundedVector3d(plane.XAxis);
            // ReadPlane reconstructs this axis from the written normal and U direction.
            var v = new RoundedVector3d(plane.ZAxis.Cross(plane.XAxis));
            var normal = u.Cross(v);
            var normalLength = normal.ScaledLength();
            if (!(normalLength.Low > 0 && normalLength.IsFinite))
                return false;

            var center = new RoundedVector3d(conicFrame.Origin);
            var height = (center - origin).Dot(normal).Magnitude;
            var alongX = (RoundedInterval)new RoundedVector3d(conicFrame.XAxis).Dot(normal).Magnitude;
            var alongY = (RoundedInterval)new RoundedVector3d(conicFrame.YAxis).Dot(normal).Magnitude;
            var extent = xRadius == yRadius ? alongX.TightAdd(alongY).TightMultiply(xRadius) :
                alongX.TightMultiply(xRadius).TightAdd(alongY.TightMultiply(yRadius));
            var planeGap = extent.TightAdd(height).TightDivide(normalLength);
            if (!(planeGap.High <= fit))
                return false;

            var emittedKnots = pcurve["knots"]!.AsArray();
            if (emittedKnots.Count != rawKnots.Length)
                return false;
            for (var i = 0; i < rawKnots.Length; i++)
                if (emittedKnots[i]!.GetValue<double>() != rawKnots[i])
                    return false;

            var poles = pcurve["poles"]!["points"]!.AsArray();
            if (poles.Count != form.ControlPoints.Length)
                return false;
            // Identical knots and positive weights make each lifted point difference a convex
            // combination of the control offsets, including on the selected trim interval.
            for (var i = 0; i < poles.Count; i++)
            {
                var pole = poles[i]!;
                if (pole["weight"]!.GetValue<double>() != form.Weights[i])
                    return false;
                var uv = pole["point"]!;
                var lifted = origin + u * uv["u"]!.GetValue<double>() + v * uv["v"]!.GetValue<double>();
                var gap = (lifted - new RoundedVector3d(form.ControlPoints[i])).ScaledLength();
                if (!(gap.High <= fit))
                    return false;
            }
            return CanRefitOnPlane(plane, reversed);
        }

        private bool CanRefitOnPlane(Frame3d frame, bool reversed)
        {
            try
            {
                // CADIR reads the spatial conic and recovers its UV spline. Run that fitter
                // in the decoded plane at a fraction of the guaranteed readback allowance.
                var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.ZAxis.Cross(frame.XAxis));
                var boundary = new SurfaceBoundaryEdge(conic, new(range.First, range.Last), reversed);
                if (!SurfaceBoundaryExtent.TryMeasure(plane, [[boundary]], refitTolerance, out var bounds))
                    return false;
                return SurfaceParameterCurves.TryFit(plane, boundary, out _, refitTolerance, bounds);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }

        // The raw pcurve table and its directed station range are independent of the angular carrier.
        internal void Apply() => SetCarrier(edgeCarrier, curveRow, geometry);

        private void SetCarrier(JsonObject carrier, JsonObject row, JsonNode replacement)
        {
            row["geometry"] = replacement;
            carrier["param_range"] = ParameterRange(range, reverse: false);
        }
    }
}
