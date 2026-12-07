// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts map_pcurves, edge_pcurves, curve_2d and scale_curve_2d in step-export/src/map.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    internal StepFileParameterCurveIndex IndexFileParameterCurves(IEnumerable<(StepTopologyBody Body, StepFileUnits Units)> bodies)
    {
        var edges = ImmutableSortedDictionary.CreateBuilder<ulong, ImmutableArray<StepFileParameterCurve>>();
        var surfaces = ImmutableSortedDictionary.CreateBuilder<ulong, ulong>();
        var diagnostics = ImmutableArray.CreateBuilder<StepFileDiagnostic>();
        foreach (var (body, units) in bodies)
        {
            foreach (var edge in body.Edges)
            {
                if (edges.ContainsKey(edge.Id))
                    continue;
                try
                {
                    var curves = ReadFileEdgeParameterCurves(edge.CurveId, units, diagnostics);
                    if (!curves.IsEmpty)
                        edges.Add(edge.Id, curves);
                }
                catch (Exception error) when (error is StepGeometryDataException or NotSupportedException)
                {
                    diagnostics.Add(new(edge.Id, error.Message));
                }
            }
            foreach (var face in body.Faces)
                if (face.SurfaceId is ulong surface)
                    surfaces[face.Id] = surface;
        }
        return new(edges.ToImmutable(), surfaces.ToImmutable(), diagnostics.ToImmutable());
    }

    private ImmutableArray<StepFileParameterCurve> ReadFileEdgeParameterCurves(ulong curveId, StepFileUnits units,
        ImmutableArray<StepFileDiagnostic>.Builder diagnostics)
    {
        var curve = FileTrimBasis(curveId);
        if (curve.Records.Length != 1 ||
            curve.Name is not ("SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE"))
            return [];
        var associated = ReadList(curve.Id, curve.Parameters.ElementAtOrDefault(2), "associated geometry");
        var result = ImmutableArray.CreateBuilder<StepFileParameterCurve>();
        foreach (var item in associated)
        {
            var entity = Entity(Reference(curve.Id, item, "associated geometry"));
            if (entity.Records.Length != 1 || entity.Name != "PCURVE")
                continue;
            try
            {
                result.Add(ReadFileParameterCurve(entity, units));
            }
            catch (Exception error) when (error is StepGeometryDataException or NotSupportedException)
            {
                diagnostics.Add(new(entity.Id, error.Message));
            }
        }
        return result.ToImmutable();
    }

    private StepFileParameterCurve ReadFileParameterCurve(StepEntity entity, StepFileUnits units)
    {
        var surface = Entity(ReferenceAt(entity, 1, "parameter curve surface"));
        var scale = FileChartScale(surface, units);
        var representation = TopologyEntity(ReferenceAt(entity, 2, "parameter curve representation"), "DEFINITIONAL_REPRESENTATION");
        var items = TopologyReferences(representation, 1, "parameter curve representation item");
        ulong? selected = null;
        foreach (var id in items)
        {
            if (Entity(id).FindRecord("AXIS2_PLACEMENT_2D") is not null)
                continue;
            if (selected is not null)
                throw new StepGeometryDataException(representation.Id, "Expected one curve in the definitional representation.");
            selected = id;
        }
        if (selected is not ulong definition)
            throw new StepGeometryDataException(representation.Id, "The definitional representation has no curve.");
        var (curve, trim) = ReadFileUvCurve(definition, scale, units.RadiansPerAngleUnit, 0);
        return new(entity.Id, surface.Id, curve, trim);
    }

    private (StepFileUvCurve Curve, TrimIntervalRecord? Trim) ReadFileUvCurve(ulong id, Coordinate2 chartScale, double angle, int depth,
        bool planarForm = true)
    {
        if (depth > TopologyReferenceDepth)
            throw TopologyDepthError(id);
        var entity = Entity(id);
        if (entity.Records.Length == 1)
            switch (entity.Name)
            {
                case "TRIMMED_CURVE":
                    var (basis, _) = ReadFileUvCurve(ReferenceAt(entity, 1, "parameter trim basis"), chartScale, angle, depth + 1, planarForm);
                    if (!planarForm)
                        return (basis, null);
                    if (entity.Parameters.Length < 4)
                        throw new StepGeometryDataException(id, "The trimmed curve has incomplete selectors.");
                    var factor = basis is StepFileUvCurve.Conic ? angle : 1;
                    var start = NumericTrim(entity.Parameters[2]);
                    var end = NumericTrim(entity.Parameters[3]);
                    return (basis, start is double first && end is double last ? new(first * factor, last * factor) : null);
                case "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE":
                    return ReadFileUvCurve(ReferenceAt(entity, 1, "spatial curve reference"), chartScale, angle, depth + 1, planarForm: false);
                case "CIRCLE" or "ELLIPSE" when planarForm:
                    return (ReadFileUvConic(id, chartScale), null);
                case "LINE":
                    var raw = (StepAnalyticCurveRecord.Line)ReadCurveCore(id, new(3, new(1, 1, 1), new(1, 1, 1)));
                    var vector = raw.Vector;
                    var ratio = vector.Orientation;
                    var norm = double.Hypot(double.Hypot(ratio.X, ratio.Y), ratio.Z);
                    return (new StepFileUvCurve.Line(ScaleUv(id, raw.Origin.X, raw.Origin.Y, chartScale),
                        ScaleUv(id, ratio.X / norm * vector.Magnitude, ratio.Y / norm * vector.Magnitude, chartScale)), null);
                case "POLYLINE":
                    var points = ReadPolyline(id, new Space(3, new(chartScale.X, chartScale.Y, 0), new(1, 1, 1)));
                    var spec = StepKnotSpecification.PiecewiseBezier;
                    var spline = new StepSplineCurveRecord(1, points, [], ImpliedKnots(id, points.Length, 1, spec),
                        spec, StepSplineCurveForm.PolylineForm, StepLogical.Unknown, StepLogical.Unknown);
                    return (new StepFileUvCurve.Spline(spline), null);
            }
        if (entity.FindRecord("B_SPLINE_CURVE") is not null ||
            entity.Name is "B_SPLINE_CURVE_WITH_KNOTS" or "UNIFORM_CURVE" or "QUASI_UNIFORM_CURVE" or "BEZIER_CURVE")
        {
            CheckFileSplineDefinition(id, surface: false);
            return (new StepFileUvCurve.Spline(ReadSplineCurveCore(id, new(3, new(chartScale.X, chartScale.Y, 0), new(1, 1, 1)))), null);
        }
        throw Unsupported(entity, "file parameter curve");
    }

    private StepFileUvCurve.Conic ReadFileUvConic(ulong id, Coordinate2 factors)
    {
        var curve = ReadAnalyticCurve(id, new Coordinate2(1, 1));
        var (placement, a, b) = curve switch
        {
            StepAnalyticCurveRecord.Circle circle => (circle.Placement, circle.Radius, circle.Radius),
            StepAnalyticCurveRecord.Ellipse ellipse => (ellipse.Placement, ellipse.FirstSemiaxis, ellipse.SecondSemiaxis),
            _ => throw new NotSupportedException($"STEP instance #{id} is not a conic parameter curve."),
        };
        var direction = placement.ReferenceDirection ?? new(1, 0, 0);
        var normalization = double.Hypot(direction.X, direction.Y);
        var x = direction.X / normalization;
        var y = direction.Y / normalization;
        return new(ScaleUv(id, placement.Origin.X, placement.Origin.Y, factors), ScaleUv(id, a * x, a * y, factors),
            ScaleUv(id, -b * y, b * x, factors));
    }

    private static Coordinate2 FileChartScale(StepEntity surface, StepFileUnits units)
    {
        var length = units.MillimetersPerLengthUnit;
        var angle = units.RadiansPerAngleUnit;
        if (surface.Records.Length != 1)
            return surface.FindRecord("B_SPLINE_SURFACE") is not null ? new(1, 1) : throw Unsupported(surface, "file parameter curve chart");
        return surface.Name switch
        {
            "PLANE" => new(length, length),
            "CYLINDRICAL_SURFACE" or "CONICAL_SURFACE" => new(angle, length),
            "SPHERICAL_SURFACE" or "TOROIDAL_SURFACE" => new(angle, angle),
            "B_SPLINE_SURFACE_WITH_KNOTS" or "UNIFORM_SURFACE" or "QUASI_UNIFORM_SURFACE" or "BEZIER_SURFACE" => new(1, 1),
            _ => throw Unsupported(surface, "file parameter curve chart"),
        };
    }

    private static Coordinate2 ScaleUv(ulong id, double u, double v, Coordinate2 scale)
    {
        var result = new Coordinate2(u * scale.X, v * scale.Y);
        return result.IsFinite ? result : throw new StepGeometryDataException(id, "The scaled UV coordinates are not finite.");
    }

    private static double? NumericTrim(StepParameter parameter)
    {
        if (parameter is not StepParameter.List selectors)
            return null;
        foreach (var selector in selectors.Items)
        {
            var value = selector switch
            {
                StepParameter.Typed { Name: "PARAMETER_VALUE", Arguments: [var first, ..] } => first.AsNumber(),
                StepParameter.Integer or StepParameter.Real => selector.AsNumber(),
                _ => null,
            };
            if (value.HasValue)
                return value;
        }
        return null;
    }

    private StepEntity FileTrimBasis(ulong id)
    {
        for (var depth = 0; depth <= TopologyReferenceDepth; depth++)
        {
            var entity = Entity(id);
            if (entity.Records.Length != 1 || entity.Name != "TRIMMED_CURVE")
                return entity;
            id = ReferenceAt(entity, 1, "trim basis");
        }
        throw TopologyDepthError(id);
    }
}
