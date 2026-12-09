// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's CADIR use of STEP carrier admission from end vertices.

using System.Text.Json;
using TedToolkit.Geometry.Convert.Step;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private static CurveCarrier ReadImplicitCarrier(JsonElement geometry, Point3d start, Point3d end, string edge, CarrierFit fit,
            double projectionTolerance, int depth = 0, double deviationScale = 1)
        {
            var kind = ReadText(geometry, "kind");
            switch (kind)
            {
                case "line":
                    var origin = Read(ReadCoordinate(geometry, "origin"));
                    var direction = ReadDirection(geometry, "direction");
                    var first = start.OffsetFrom(origin).Dot(direction);
                    var last = end.OffsetFrom(origin).Dot(direction);
                    var range = new ParameterInterval(first, last);
                    if (!(range.Length > 0 && double.IsFinite(range.Length)))
                        throw new JsonException($"CADIR edge '{edge}' has an empty or nonfinite parameter interval.");
                    return ReadCurve(geometry, range, edge, fit, depth, deviationScale);
                case "circle":
                case "ellipse":
                    return BoundConic(geometry, kind, start, end, edge);
                case "nurbs":
                case "polyline":
                    var spline = kind == "nurbs" ? ReadSplineCarrier(geometry).Curve : ReadPolyline(geometry, null, edge);
                    try
                    {
                        var bound = StepGeometryReader.BoundSplineEdge(0, spline, new(1, start), new(2, end),
                            sameSense: true, projectionTolerance);
                        return new(bound.Curve, bound.Interval, ReadCurveDeviation(geometry, deviationScale), 0);
                    }
                    catch (StepGeometryException exception)
                    {
                        throw new JsonException($"CADIR edge '{edge}' has no usable interval between its vertices.", exception);
                    }
                case "transformed":
                    var placement = ReadCarrierPlacement(geometry, depth);
                    if (!placement.Transform.TryInverseTransform(start, out var lower) ||
                        !placement.Transform.TryInverseTransform(end, out var upper))
                        throw new NotSupportedException($"CADIR edge '{edge}' has a placement with no finite inverse.");
                    var inner = ReadImplicitCarrier(ReadObject(geometry, "basis"), lower, upper, edge, fit.Through(placement),
                        projectionTolerance / placement.Scale, depth + 1, deviationScale * placement.Scale);
                    return PlaceCurve(inner, placement, fit, deviationInModelSpace: true);
                default:
                    throw new NotSupportedException($"CADIR edge '{edge}' requires a bounded parameter interval for this carrier.");
            }
        }

        private static (CurveCarrier Line, bool WithVertexOrder) BindDirectLine(JsonElement geometry,
            Point3d start, Point3d end, string edge)
        {
            var direction = ReadDirection(geometry, "direction");
            var origin = Read(ReadCoordinate(geometry, "origin"));
            var (interval, lower, upper, withVertexOrder) = InferRepresentedLine(RepresentedLine(origin, direction), start, end, edge);
            return (new(BoundedLine(lower, upper, interval, edge), interval, 0, 0), withVertexOrder);
        }

        private static (CurveCarrier Line, bool WithVertexOrder) BindPlacedLine(CurveCarrier carrier,
            NativeLineBasis native, Point3d start, Point3d end, string edge)
        {
            var (interval, _, _, withVertexOrder) = InferRepresentedLine(native, start, end, edge);
            if (!withVertexOrder)
                (start, end) = (end, start);

            // Keep the transformed physical affine span and use the represented clock.
            var spline = (BSplineCurve)carrier.Curve;
            var controls = spline.ControlPoints;
            var reverse = EndpointGap(controls[1], controls[0]) < EndpointGap(controls[0], controls[1]);
            var bounded = reverse ? spline.Reverse().Reparameterize(interval) : spline.Reparameterize(interval);
            return (carrier with { Curve = bounded, Interval = interval }, withVertexOrder);

            double EndpointGap(Point3d firstPoint, Point3d lastPoint) =>
                Math.Max(firstPoint.OffsetFrom(start).Length, lastPoint.OffsetFrom(end).Length);
        }

        private static (ParameterInterval Interval, Point3d Lower, Point3d Upper, bool WithVertexOrder) InferRepresentedLine(
            NativeLineBasis native, Point3d start, Point3d end, string edge)
        {
            // STEP record_edge obtains the clock from the represented world-space line.
            var step = native.End.OffsetFrom(native.Start);
            var squared = step.Dot(step);
            if (!(squared > 0 && double.IsFinite(squared)))
                throw new JsonException($"CADIR edge '{edge}' has a represented line of no length.");
            var first = start.OffsetFrom(native.Start).Dot(step) / squared;
            var last = end.OffsetFrom(native.Start).Dot(step) / squared;
            var speed = Math.Sqrt(squared);
            var width = Math.Abs(last - first);
            if (!(double.IsFinite(width) && width * speed > 1e-12 * (1 + Math.Max(Math.Abs(first), Math.Abs(last)) * speed)))
                throw new JsonException($"CADIR edge '{edge}' is degenerate on its represented line.");

            var interval = new ParameterInterval(first, last);
            var withVertexOrder = first < last;
            if (!withVertexOrder)
                (start, end) = (end, start);
            var lower = EvaluateNative(interval.Min);
            var upper = EvaluateNative(interval.Max);
            var along = EndpointGap(lower, upper);
            var against = EndpointGap(upper, lower);
            if (against < along)
            {
                (start, end) = (end, start);
                withVertexOrder = !withVertexOrder;
                along = against;
            }
            if (!(1.5 * along <= 1))
                throw new JsonException($"CADIR edge '{edge}' has a vertex off its represented line.");

            return (interval, lower, upper, withVertexOrder);

            Point3d EvaluateNative(double parameter) => new(native.Start.X + step.X * parameter,
                native.Start.Y + step.Y * parameter, native.Start.Z + step.Z * parameter);

            double EndpointGap(Point3d firstPoint, Point3d lastPoint) =>
                Math.Max(firstPoint.OffsetFrom(start).Length, lastPoint.OffsetFrom(end).Length);
        }

        private static CurveCarrier BoundConic(JsonElement geometry, string kind, Point3d start, Point3d end, string edge)
        {
            var curve = ReadCurveShape(geometry, kind, new(0, Math.Tau), edge);
            var (frame, xRadius, yRadius) = curve switch
            {
                Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
                Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
                _ => throw new NotSupportedException($"CADIR edge '{edge}' requires a closed conic carrier."),
            };
            var from = Angle(start);
            var span = start == end ? Math.Tau : PeriodicParameterMath.PositiveRemainder(Angle(end) - from, Math.Tau);
            if (!(span > 0 && double.IsFinite(span) && from + span > from))
                throw new JsonException($"CADIR edge '{edge}' has an empty conic interval.");
            return new(curve, new(from, from + span), 0, 0);

            double Angle(Point3d point)
            {
                var local = frame.ToLocal(point);
                return PeriodicParameterMath.PositiveRemainder(Math.Atan2(local.Y / yRadius, local.X / xRadius), Math.Tau);
            }
        }

        private static CurveCarrier PlaceCurve(CurveCarrier inner, CarrierPlacement placement, CarrierFit fit,
            bool deviationInModelSpace = false)
        {
            var placed = placement.Place(inner.Curve);
            var nativeLine = inner.NativeLine?.Place(placement.Transform);
            var nativeOpenConicOrigin = inner.NativeOpenConicOrigin is { } origin
                ? MapNativePoint(placement.Transform, origin) : (Point3d?)null;
            double roundoff;
            if (nativeLine is { } line)
            {
                var (reach, directionRoundoff) = line.Measure(fit.Reach);
                roundoff = placement.Certify(reach, inner.Roundoff, fit.Tolerance, directionRoundoff);
            }
            else
            {
                // The modeled edge ends bound the distance from a parabola's vertex or a hyperbola's center.
                var reach = nativeOpenConicOrigin is { } conic
                    ? fit.Reach + 2 * NativeLength(conic.OffsetFrom(default)) : CurveReach(placed);
                roundoff = placement.Certify(reach, inner.Roundoff, fit.Tolerance);
            }
            var deviation = deviationInModelSpace ? inner.Deviation : inner.Deviation * placement.Scale;
            if (!double.IsFinite(deviation))
                throw new ArithmeticException("The CADIR carrier deviation exceeds the finite range.");
            return new(placed, inner.Interval, deviation, roundoff, nativeLine, nativeOpenConicOrigin);
        }
    }
}
