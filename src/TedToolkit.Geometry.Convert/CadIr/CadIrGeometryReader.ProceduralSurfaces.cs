// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CADIR procedural sweeps and the bounded STEP forms they use.

using System.Text.Json;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private bool TryReadSolvedCache(JsonElement geometry, string arena, out JsonElement solved, out double tolerance)
        {
            tolerance = 0;
            if (!geometry.TryGetProperty("cache", out solved) || solved.ValueKind == JsonValueKind.Null ||
                ReadText(solved, "kind") == "unknown")
                return false;

            var construction = model.Find(arena, ReadText(geometry, "construction"));
            var definition = ReadObject(construction, "definition");
            var kind = ReadText(definition, "kind");
            var supported = arena == "procedural_curves" ? kind == "exact" :
                kind is "exact" or "ruled" or "linear_sweep" or "axis_revolution" or "extrusion" or "revolution";
            if (!supported)
                throw new NotSupportedException($"CADIR construction '{kind}' has an unsupported solved-cache contract.");
            if (!definition.TryGetProperty("cache", out var declaration) || declaration.ValueKind == JsonValueKind.Null)
                return true;

            if (declaration.ValueKind != JsonValueKind.Object)
                throw new JsonException("The CADIR solved-cache contract must be an object.");

            if (declaration.TryGetProperty("layout", out var layout))
            {
                switch (ReadText(layout))
                {
                    case "legacy":
                        if (!declaration.TryGetProperty("cache", out declaration) || declaration.ValueKind == JsonValueKind.Null)
                            return true;
                        break;
                    case "revision":
                        declaration = ReadObject(ReadObject(declaration, "form"), "cache");
                        if (ReadText(declaration, "kind") != "solved_cache")
                            throw new JsonException("A CADIR procedural cache requires a declared solved-cache form.");
                        break;
                    default:
                        throw new JsonException("The CADIR solved-cache contract has an invalid layout.");
                }
            }
            tolerance = ReadNumber(Get(declaration, "fit_tolerance"));
            if (tolerance < 0)
                throw new JsonException("A CADIR solved-cache fit tolerance must be nonnegative.");
            return true;
        }

        private (ISurface3d Surface, LinearExtrusionSurfaceRecord? Sweep, bool ReversesNormal, double DirectrixFit) ReadProceduralSurface(
            JsonElement geometry, string face, IReadOnlyList<SurfaceBoundaryEdge>[] spatial, double tolerance)
        {
            var construction = model.Find("procedural_surfaces", ReadText(geometry, "construction"));
            var definition = ReadObject(construction, "definition");
            var kind = ReadText(definition, "kind");
            if (kind is not ("linear_sweep" or "extrusion" or "axis_revolution" or "revolution"))
                throw new NotSupportedException($"CADIR face '{face}' has an unsupported procedural surface definition.");
            var directrix = ReadText(definition, "directrix");
            var profileGeometry = ReadObject(model.Find("curves", directrix), "geometry");
            if (spatial.Length == 0)
                throw new NotSupportedException($"CADIR procedural face '{face}' requires a spatial boundary.");
            var directrixFit = 0d;
            if (ReadText(profileGeometry, "kind") == "procedural")
            {
                if (!TryReadSolvedCache(profileGeometry, "procedural_curves", out var solved, out directrixFit))
                    throw new NotSupportedException($"CADIR procedural face '{face}' requires a solved cache for directrix '{directrix}'.");
                if (directrixFit > tolerance)
                    throw new NotSupportedException($"CADIR procedural face '{face}' has a cache fit for directrix '{directrix}' above its face tolerance.");
                profileGeometry = solved;
            }

            if (kind is "axis_revolution" or "revolution")
            {
                var origin = Read(ReadCoordinate(definition, "axis_origin"));
                var direction = ReadDirection(definition, "axis_direction");
                var reversed = kind == "revolution" && !ReadFlag(Get(definition, "transposed"));
                var profile = ReadRevolutionDirectrix(profileGeometry, origin, direction, spatial, face, tolerance);
                return (new PlacedRevolutionSurface3d(profile, origin, direction, Transform3d.Identity), null, reversed, directrixFit);
            }

            var (spline, label) = ReadLinearSweep(face, definition, profileGeometry, spatial, tolerance);
            return (spline, label, kind == "extrusion" && ReversesExtrusion(definition), directrixFit);
        }

        private CarrierFit DirectrixPlacementFit(JsonElement geometry, double tolerance, ReadOnlySpan<Point3d> lineBoundary = default) =>
            PlacementFitFor(ReadText(geometry, "kind"), new(tolerance, ControlReach(lineBoundary)));

        private static CurveCarrier ReadFiniteDirectrix(JsonElement geometry, string face, CarrierFit fit, int depth = 0)
        {
            var kind = ReadText(geometry, "kind");
            switch (kind)
            {
                case "transformed":
                    var placement = ReadCarrierPlacement(geometry, depth);
                    var inner = ReadFiniteDirectrix(ReadObject(geometry, "basis"), face, fit.Through(placement), depth + 1);
                    return PlaceCurve(inner, placement, fit);
                case "circle" or "ellipse":
                    return ReadCurve(geometry, new(0, Math.Tau), face, fit);
                case "polyline":
                    var polyline = ReadPolyline(geometry, null, face);
                    return new(polyline, new(polyline.DomainStart, polyline.DomainEnd), ReadCurveDeviation(geometry), 0);
                case "nurbs":
                    var (spline, periodic) = ReadSplineCarrier(geometry);
                    if (periodic && !SplineClosure.IsClosed(spline))
                        throw new JsonException($"CADIR procedural face '{face}' has an open periodic directrix.");
                    return new(spline, new(spline.DomainStart, spline.DomainEnd), 0, 0);
                default:
                    throw new NotSupportedException($"CADIR procedural face '{face}' requires a supported finite directrix.");
            }
        }

        private readonly record struct LineDirectrix(Point3d Origin, Vector3d Derivative, double Roundoff);

        private static bool HasLineBasis(JsonElement geometry)
        {
            for (var depth = 0; depth <= MaximumPlacements; depth++)
            {
                var kind = ReadText(geometry, "kind");
                if (kind != "transformed")
                    return kind == "line";
                geometry = ReadObject(geometry, "basis");
            }
            throw new NotSupportedException("The CADIR carrier exceeds the maximum placement depth.");
        }

        private static LineDirectrix ReadLineDirectrix(JsonElement geometry, CarrierFit fit, int depth = 0)
        {
            if (ReadText(geometry, "kind") == "line")
            {
                var bareOrigin = Read(ReadCoordinate(geometry, "origin"));
                var direction = ReadDirection(geometry, "direction");
                return new(bareOrigin, direction, LineDirectionRoundoff(bareOrigin, bareOrigin.Along(direction, 1), fit.Reach));
            }

            var placement = ReadCarrierPlacement(geometry, depth);
            var inner = ReadLineDirectrix(ReadObject(geometry, "basis"), fit.Through(placement), depth + 1);
            var origin = placement.Transform.Transform(inner.Origin);
            // The derivative carries the similarity scale so each authored parameter keeps its spatial point.
            var derivative = placement.Transform.Transform(inner.Derivative);
            var end = origin.Along(derivative, 1);
            var speed = derivative.Length;
            if (!origin.IsFinite || !end.IsFinite || !(speed > 0 && double.IsFinite(speed)))
                throw new NotSupportedException("A CADIR line directrix placement produced an unrepresentable carrier.");

            var rounding = LineDirectionRoundoff(origin, end, fit.Reach);
            var reach = fit.Reach + Math.Max(Norm(origin), Norm(end));
            var placementBound = placement.Certify(reach, inner.Roundoff, fit.Tolerance - rounding);
            return new(origin, derivative, placementBound + rounding);
        }

        private static double LineDirectionRoundoff(Point3d origin, Point3d end, double reach)
        {
            // Bound the error of the origin plus one parameter step over the portion used by the face.
            var endpointError = 2 * MachineEpsilon * Norm(end);
            var length = end.OffsetFrom(origin).Length;
            return length > endpointError
                ? endpointError * (reach + Norm(origin)) / (length - endpointError)
                : double.PositiveInfinity;
        }

        private ICurve3d ReadRevolutionDirectrix(JsonElement geometry, Point3d axisOrigin, Vector3d axis,
            IReadOnlyList<SurfaceBoundaryEdge>[] spatial, string face, double tolerance)
        {
            if (!HasLineBasis(geometry))
                return ReadFiniteDirectrix(geometry, face, DirectrixPlacementFit(geometry, tolerance)).Curve;

            var boundary = SampleSpatialBoundary(spatial).ToArray();
            var line = ReadLineDirectrix(geometry, DirectrixPlacementFit(geometry, tolerance, boundary));
            var speed = line.Derivative.Length;
            var projection = line.Derivative.Divide(speed).Dot(axis);
            if (Math.Abs(projection) <= 1e-12)
                return BoundTransverseRevolutionLine(line, axisOrigin, axis, boundary, face, tolerance);

            // Rotation preserves axial height. This recovers the line's original
            // parameters without choosing a meridian for the spatial boundary.
            var offset = line.Origin.OffsetFrom(axisOrigin).Dot(axis);
            var range = ParameterInterval.Empty;
            foreach (var point in boundary)
                range = range.Include((point.OffsetFrom(axisOrigin).Dot(axis) - offset) / projection / speed);
            return PadLineProfile(line.Origin, line.Derivative, range, face);
        }

        private static BSplineCurve BoundTransverseRevolutionLine(LineDirectrix line, Point3d axisOrigin,
            Vector3d axis, ReadOnlySpan<Point3d> boundary, string face, double tolerance)
        {
            var transverse = RejectAxis(line.Derivative);
            var speed = transverse.Length;
            if (!(speed > 0 && double.IsFinite(speed)))
                throw new JsonException($"CADIR revolution '{face}' has no finite transverse line direction.");
            var normal = transverse.Divide(speed);
            var originOffset = RejectAxis(line.Origin.OffsetFrom(axisOrigin));
            var footDistance = -originOffset.Dot(normal);
            var minimumRadius = originOffset.Add(normal.Scale(footDistance)).Length;
            var range = ParameterInterval.Empty;
            foreach (var point in boundary)
            {
                var radius = RejectAxis(point.OffsetFrom(axisOrigin)).Length;
                if (!(radius + tolerance >= minimumRadius))
                    throw new JsonException($"A CADIR boundary of revolution '{face}' is inside the line's nearest orbit.");

                // The transverse line has the same radius on either side of its foot.
                // Use the forward branch and stop the profile at the foot.
                var delta = radius > minimumRadius
                    ? radius * Math.Sqrt((radius - minimumRadius) / radius * (1 + minimumRadius / radius))
                    : 0;
                var parameter = (footDistance + delta) / speed;
                if (!(Math.Abs(point.OffsetFrom(line.Origin.Along(line.Derivative, parameter)).Dot(axis)) <= tolerance))
                    throw new JsonException($"A CADIR boundary of revolution '{face}' is outside the line's axial section.");
                range = range.Include(parameter);
            }
            return PadLineProfile(line.Origin, line.Derivative, range, face, footDistance / speed);

            Vector3d RejectAxis(Vector3d offset) => offset.Subtract(axis.Scale(offset.Dot(axis)));
        }

        private static bool ReversesExtrusion(JsonElement definition)
        {
            if (!definition.TryGetProperty("cache", out var cache) || cache.ValueKind != JsonValueKind.Object ||
                !cache.TryGetProperty("layout", out var layout) || ReadText(layout) != "revision")
                return false;
            return ReadOptionalArray(ReadObject(cache, "form"), "flags") is [var first, ..] && ReadFlag(first);
        }

        private (BSplineSurface Surface, LinearExtrusionSurfaceRecord Definition) ReadLinearSweep(string face, JsonElement definition,
            JsonElement profileGeometry, IReadOnlyList<SurfaceBoundaryEdge>[] spatial, double tolerance)
        {
            var translation = ReadVector(ReadCoordinate(definition, "direction"));
            var speed = translation.Length;
            if (!(speed > 0 && double.IsFinite(speed)))
                throw new JsonException($"CADIR linear sweep '{face}' has no finite sweep direction.");
            var axis = translation.Divide(speed);
            var boundary = SampleSpatialBoundary(spatial).ToArray();
            BSplineCurve profile;
            if (HasLineBasis(profileGeometry))
                profile = BoundLineDirectrix(ReadLineDirectrix(profileGeometry, DirectrixPlacementFit(profileGeometry, tolerance, boundary)),
                    axis, boundary, face);
            else
            {
                var directrix = ReadFiniteDirectrix(profileGeometry, face, DirectrixPlacementFit(profileGeometry, tolerance)).Curve;
                profile = directrix as BSplineCurve ?? BoundConicDirectrix(directrix, axis, spatial, face);
            }
            var reference = profile.ControlPoints[0];
            var profileExtent = new ParameterInterval(0d);
            foreach (var point in profile.ControlPoints)
                profileExtent = profileExtent.Include(point.OffsetFrom(reference).Dot(axis));

            var boundaryExtent = new ParameterInterval(boundary[0].OffsetFrom(reference).Dot(axis));
            foreach (var point in boundary)
                boundaryExtent = boundaryExtent.Include(point.OffsetFrom(reference).Dot(axis));
            var lower = boundaryExtent.Min - profileExtent.Max;
            var upper = boundaryExtent.Max - profileExtent.Min;
            var margin = .1 * (upper - lower) + .001;
            var axial = new ParameterInterval((lower - margin) / speed, (upper + margin) / speed);
            if (!(axial.Length > 0 && double.IsFinite(axial.Length)))
                throw new JsonException($"CADIR linear sweep '{face}' has no finite axial range.");

            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, translation, axial);
            return (surface, new(BrepConverter.WriteCurve(profile), Write(translation)));
        }

        private static BSplineCurve BoundConicDirectrix(ICurve3d conic, Vector3d axis,
            IReadOnlyList<SurfaceBoundaryEdge>[] spatial, string face)
        {
            var (frame, radiusX, radiusY) = conic switch
            {
                Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
                Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
                _ => throw new InvalidOperationException(),
            };
            var transverse = frame.ZAxis.Dot(axis);
            if (!(Math.Abs(transverse) > 1e-9))
                throw new NotSupportedException($"CADIR sweep '{face}' lies in its conic directrix plane.");

            var x = frame.XAxis.Dot(axis) / transverse;
            var y = frame.YAxis.Dot(axis) / transverse;
            var walks = spatial.Select(ring => ring.SelectMany(edge =>
                StepGeometryReader.SampleExtrusionBoundary(edge, edge.IsReversed)).Select(Angle));
            var seam = spatial.SelectMany(ring => ring).GroupBy(edge => (edge.Curve, edge.Interval))
                .Where(group => group.Count() == 2).SelectMany(group =>
                    StepGeometryReader.SampleExtrusionBoundary(group.First())).Select(Angle);
            var span = StepGeometryReader.ClosedExtrusionProfileSpan(walks, seam, []);
            var (form, _) = conic is Circle3d circular
                ? ConicSplineForm.Create(circular, span.Min, span.Max)
                : ConicSplineForm.Create((Ellipse3d)conic, span.Min, span.Max);
            return form.TryToBSplineCurve(out var spline) ? spline :
                throw new JsonException($"CADIR sweep '{face}' has no finite conic spline form.");

            double Angle(Point3d point)
            {
                var local = frame.ToLocal(point);
                var u = Math.FusedMultiplyAdd(-x, local.Z, local.X) / radiusX;
                var v = Math.FusedMultiplyAdd(-y, local.Z, local.Y) / radiusY;
                return Math.Atan2(v, u);
            }
        }

        private static BSplineCurve BoundLineDirectrix(LineDirectrix line, Vector3d sweepAxis, Point3d[] boundary, string face)
        {
            var speed = line.Derivative.Length;
            var transverse = sweepAxis.Cross(line.Derivative.Divide(speed));
            var scale = transverse.LengthSquared;
            if (!(scale > 1e-12))
                throw new NotSupportedException($"CADIR sweep '{face}' is parallel to its line directrix.");
            var projection = transverse.Cross(sweepAxis).Divide(scale);
            var range = ParameterInterval.Empty;
            foreach (var point in boundary)
                range = range.Include(point.OffsetFrom(line.Origin).Dot(projection) / speed);
            return PadLineProfile(line.Origin, line.Derivative, range, face);
        }

        private static IEnumerable<Point3d> SampleSpatialBoundary(IReadOnlyList<SurfaceBoundaryEdge>[] spatial) =>
            spatial.SelectMany(ring => ring).SelectMany(edge => StepGeometryReader.SampleExtrusionBoundary(edge));

        private static BSplineCurve PadLineProfile(Point3d origin, Vector3d direction, ParameterInterval range, string face,
            double minimum = double.NegativeInfinity)
        {
            var margin = .1 * range.Length + .001;
            var first = Math.Max(minimum, range.Min - margin);
            var last = range.Max + margin;
            var start = origin.Along(direction, first);
            var end = origin.Along(direction, last);
            if (!(first < last && double.IsFinite(last - first)) || !start.IsFinite || !end.IsFinite || start == end)
                throw new JsonException($"CADIR face '{face}' has no finite bounded line profile.");
            return new(1, [start, end], [first, first, last, last]);
        }
    }
}
