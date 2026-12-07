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
            double projectionTolerance, int depth = 0)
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
                    return ReadCurve(geometry, range, edge, fit, depth);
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
                        return new(bound.Curve, bound.Interval, ReadCurveDeviation(geometry), 0);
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
                        projectionTolerance / placement.Scale, depth + 1);
                    return PlaceCurve(inner, placement, fit);
                default:
                    throw new NotSupportedException($"CADIR edge '{edge}' requires a bounded parameter interval for this carrier.");
            }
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

        private static CurveCarrier PlaceCurve(CurveCarrier inner, CarrierPlacement placement, CarrierFit fit)
        {
            var placed = placement.Place(inner.Curve);
            var roundoff = placement.Certify(CurveReach(placed), inner.Roundoff, fit.Tolerance);
            var deviation = inner.Deviation * placement.Scale;
            if (!double.IsFinite(deviation))
                throw new ArithmeticException("The CADIR carrier deviation exceeds the finite range.");
            return new(placed, inner.Interval, deviation, roundoff);
        }
    }
}
