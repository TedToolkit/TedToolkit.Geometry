// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write.rs::named_interval and write/geometry.rs::curve.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private static NamedConicCandidate? TryWriteNamedEllipse(EdgeRecord edge, Coordinate3 firstVertex, Coordinate3 lastVertex,
        double bodyTolerance, string id, JsonObject edgeCarrier, JsonObject curveRow)
    {
        const int quadraticControlLimit = 4096 + 2;
        if (edge.CurveLabel is not EllipseRecord
            {
                XRadius: > 0 and < double.PositiveInfinity, YRadius: > 0 and < double.PositiveInfinity,
            } label ||
            edge.Curve is not SplineCurveRecord { Degree: 2 } spline || spline.Weights.IsDefaultOrEmpty ||
            spline.Controls.Length > quadraticControlLimit)
            return null;

        try
        {
            var form = (BSplineCurve)BrepConverter.ReadCurve(spline);
            var domain = new ParameterInterval(form.DomainStart, form.DomainEnd);
            var range = new ParameterInterval(edge.Start, edge.End);
            if (!(range.Length > 0 && domain.Min <= range.Min && range.Max <= domain.Max))
                return null;

            var authored = ReadFrame(label.Center, label.XAxis, label.YAxis);
            var axis = authored.ZAxis;
            var majorDirection = label.XRadius < label.YRadius ? authored.YAxis : authored.XAxis;
            if (!Frame3d.TryReadOrthonormalAxes(authored.Origin, majorDirection, axis.Cross(majorDirection), out var frame))
                return null;
            var major = Math.Max(label.XRadius, label.YRadius);
            var minor = Math.Min(label.XRadius, label.YRadius);
            var ellipse = new Ellipse3d(frame, major, minor);
            var readableTolerance = Math.Clamp(bodyTolerance, 1e-7, 1);
            var fit = Math.Min(readableTolerance / 8, minor / 1024);
            var scale = Math.Max(major, frame.Origin.MaximumMagnitude);
            foreach (var point in form.ControlPoints)
                scale = Math.Max(scale, point.MaximumMagnitude);
            var modelRoundoff = ((RoundedInterval)scale).TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(16))).High;
            if (!(modelRoundoff < fit) || !CertifiesNamedEllipseLocus(form, range, ellipse, modelRoundoff, fit))
                return null;

            var selected = range == domain ? form : form.Extract(range);
            if (!HomogeneousBSplineCurve.TryMeasureConicSweep(selected, frame, major, minor, out var sweep))
                return null;

            // In the decoded major-first frame, a minor-first label already has the native
            // minus-quarter-turn phase. Its raw spline pcurve still uses the original stations.
            var firstPoint = Read(firstVertex);
            var lastPoint = Read(lastVertex);
            var firstAngle = ReadAngle(firstPoint);
            var lastAngle = ReadAngle(lastPoint);
            var closed = edge.StartVertex == edge.EndVertex;
            lastAngle = closed ? firstAngle + Math.Tau : lastAngle + Math.Tau *
                Math.Round((firstAngle + sweep - lastAngle) / Math.Tau, MidpointRounding.AwayFromZero);
            var sweepGap = ((RoundedInterval)lastAngle).TightSubtract(firstAngle).TightSubtract(sweep).TightMultiply(major);
            if (!(lastAngle > firstAngle && (closed || lastAngle - firstAngle < Math.Tau) && sweepGap.Magnitude <= fit))
                return null;

            var geometry = new JsonObject
            {
                ["kind"] = "ellipse", ["center"] = Coordinate(label.Center), ["axis"] = Coordinate(Write(axis)),
                ["major_direction"] = Coordinate(Write(majorDirection)), ["major_radius"] = major, ["minor_radius"] = minor,
            };
            var (_, first, last) = WriteConic(geometry, edge with { Start = firstAngle, End = lastAngle }, 0, major, fit);
            if (!MatchesEndpoint(range.Min, ellipse.Evaluate(first), firstPoint) ||
                !MatchesEndpoint(range.Max, ellipse.Evaluate(last), lastPoint))
                return null;

            return new(new(id, first, last), ellipse, frame, major, minor, form, fit, readableTolerance / 4, geometry,
                edgeCarrier, curveRow);

            double ReadAngle(Point3d point)
            {
                var radial = point.OffsetFrom(frame.Origin);
                return Math.Atan2(radial.Dot(frame.YAxis) / minor, radial.Dot(frame.XAxis) / major);
            }

            bool MatchesEndpoint(double parameter, Point3d output, Point3d vertex)
            {
                var gap = (new RoundedVector3d(output) - new RoundedVector3d(vertex)).ScaledLength().TightAdd(modelRoundoff);
                return gap.High <= fit && form.TryBoundDistanceToPoint(new(parameter), output, out var onForm) &&
                    ((RoundedInterval)onForm).TightAdd(modelRoundoff).High <= fit;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool CertifiesNamedEllipseLocus(BSplineCurve form, ParameterInterval range, Ellipse3d ellipse,
        double modelRoundoff, double fit)
    {
        var frame = ellipse.Frame;
        var spatial = BSplineSurface.CreateRuledBand(form, form);
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
        if (!spatial.IsWithinStripSupport(new(spatial.ActiveSurfaceBounds.U, range), plane, modelRoundoff, fit, default))
            return false;

        var center = new RoundedVector3d(frame.Origin);
        var majorAxis = new RoundedVector3d(frame.XAxis) * ellipse.XRadius;
        var minorAxis = new RoundedVector3d(frame.YAxis) * ellipse.YRadius;
        var controls = new Point3d[form.ControlPoints.Length];
        var reconstructionError = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var point = form.ControlPoints[i];
            var radial = point.OffsetFrom(frame.Origin);
            var x = radial.Dot(frame.XAxis) / ellipse.XRadius;
            var y = radial.Dot(frame.YAxis) / ellipse.YRadius;
            if (!(double.IsFinite(x) && double.IsFinite(y)))
                return false;

            controls[i] = new(x, y, 0);
            var reconstructed = center + majorAxis * x + minorAxis * y;
            var gap = (reconstructed - new RoundedVector3d(point)).ScaledLength();
            reconstructionError = Math.Max(reconstructionError, gap.High);
        }

        // The positive rational basis bounds the full reconstruction error by its control offsets.
        // A unit radial displacement scales by at most the sum of the two actual semiaxis lengths.
        var modelScale = majorAxis.ScaledLength().TightAdd(minorAxis.ScaledLength()).High;
        var normalizedFit = ((RoundedInterval)fit).TightSubtract(modelRoundoff).TightSubtract(reconstructionError)
            .TightDivide(modelScale).Low;
        if (!(normalizedFit > 0 && double.IsFinite(normalizedFit)))
            return false;

        var normalized = BSplineCurve.FromControlNet(form.Degree, controls, form.Knots, form.Weights);
        var band = BSplineSurface.CreateRuledBand(normalized, normalized);
        return band.IsWithinStripSupport(new(band.ActiveSurfaceBounds.U, range), new CylinderSurface3d(Frame3d.Identity, 1),
            0, normalizedFit, default);
    }
}
