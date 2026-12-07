// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline and polyline readers in solidcore-record/src/step/read.rs.

using System.Collections.Concurrent;
using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record.Step;

public sealed partial class StepGeometryRecordReader
{
    internal const int MaxSplineDegree = 32;
    private const int MaxControlPoints = 1_000_000;
    private readonly ConcurrentDictionary<(ulong Id, Coordinate2? ParameterUnits), StepSplineCurveRecord> _splineCurves = new();
    private readonly ConcurrentDictionary<ulong, StepSplineSurfaceRecord> _splineSurfaces = new();

    /// <summary>Reads a STEP spline curve with distinct knots, authored flags, and optional rational weights.</summary>
    /// <param name="id">The instance ID of a STEP B-spline curve or one of its subtypes.</param>
    /// <param name="parameterUnits">The positive finite factors of a 2D chart, or null for model space.</param>
    /// <exception cref="StepGeometryDataException">The entity or its control net, knots, or weights are invalid.</exception>
    public StepSplineCurveRecord ReadSplineCurve(ulong id, Coordinate2? parameterUnits = null) =>
        _splineCurves.GetOrAdd((id, parameterUnits), static (key, reader) => reader.ReadSplineCurveCore(key.Id,
            reader.ReadSpace(key.ParameterUnits)), this);

    /// <summary>Reads a STEP spline surface with its original chart, control net, and authored flags.</summary>
    /// <exception cref="StepGeometryDataException">The entity or its control net, knots, or weights are invalid.</exception>
    public StepSplineSurfaceRecord ReadSplineSurface(ulong id) =>
        _splineSurfaces.GetOrAdd(id, static (key, reader) => reader.ReadSplineSurfaceCore(key), this);

    internal StepSplineCurveRecord ReadFileSplineCurve(ulong id)
    {
        CheckFileSplineDefinition(id, surface: false);
        return ReadSplineCurve(id);
    }

    internal StepSplineSurfaceRecord ReadFileSplineSurface(ulong id)
    {
        CheckFileSplineDefinition(id, surface: true);
        return ReadSplineSurface(id);
    }

    private void CheckFileSplineDefinition(ulong id, bool surface)
    {
        var entity = Entity(id);
        var (definition, parameters, offset) = SplineParameters(entity, surface);
        if (definition.ElementAtOrDefault(offset) is not StepParameter.Integer ||
            (surface && definition.ElementAtOrDefault(offset + 1) is not StepParameter.Integer))
            throw new StepGeometryDataException(id, "The file spline degree must be written as an integer.");
        if (parameters.IsDefault)
        {
            var suffix = surface ? "SURFACE" : "CURVE";
            if (entity.Records.Length > 1 && entity.FindRecord($"BEZIER_{suffix}") is null &&
                entity.FindRecord($"UNIFORM_{suffix}") is null && entity.FindRecord($"QUASI_UNIFORM_{suffix}") is null)
                throw Unsupported(entity, "file spline without explicit or implied knots");
            return;
        }
        CheckAxis(0, surface ? 2 : 1);
        if (surface)
            CheckAxis(1, 3);

        void CheckAxis(int copiesIndex, int knotsIndex)
        {
            var copies = ReadList(id, parameters.ElementAtOrDefault(copiesIndex), "knot multiplicities");
            var knots = ReadList(id, parameters.ElementAtOrDefault(knotsIndex), "knots");
            if (copies.Any(static value => value is not StepParameter.Integer))
                throw new StepGeometryDataException(id, "File knot multiplicities must be written as integers.");
            var previous = double.NegativeInfinity;
            foreach (var knot in knots)
            {
                var value = ReadNumber(id, knot);
                if (!(value > previous))
                    throw new StepGeometryDataException(id, "Distinct file knots must increase.");
                previous = value;
            }
        }
    }

    /// <summary>Reads the ordered points of a STEP polyline, including any repeated vertices.</summary>
    /// <param name="id">The instance ID of the polyline.</param>
    /// <param name="parameterUnits">The positive finite factors of a 2D chart, or null for model space.</param>
    /// <exception cref="StepGeometryDataException">The entity or its points are invalid.</exception>
    public ImmutableArray<Coordinate3> ReadPolyline(ulong id, Coordinate2? parameterUnits = null) =>
        ReadPolyline(id, ReadSpace(parameterUnits));

    private ImmutableArray<Coordinate3> ReadPolyline(ulong id, Space space)
    {
        var entity = Entity(id, "POLYLINE");
        var ids = ReadList(id, entity.Parameters.ElementAtOrDefault(1), "polyline points");
        if (ids.Length is < 2 or > MaxControlPoints)
            throw new StepGeometryDataException(id, "The polyline point count is out of range.");
        var points = ImmutableArray.CreateBuilder<Coordinate3>(ids.Length);
        AddPoints(entity, ids, space, points);
        return points.MoveToImmutable();
    }

    private StepSplineCurveRecord ReadSplineCurveCore(ulong id, Space space)
    {
        var entity = Entity(id);
        var (definition, knots, offset) = SplineParameters(entity, surface: false);
        var degree = ReadDegree(id, definition.ElementAtOrDefault(offset));
        var ids = ReadList(id, definition.ElementAtOrDefault(offset + 1), "control points");
        if (ids.Length > MaxControlPoints)
            throw new StepGeometryDataException(id, "The spline control point count is out of range.");
        var points = ImmutableArray.CreateBuilder<Coordinate3>(ids.Length);
        AddPoints(entity, ids, space, points);
        var spec = KnotSpecification(entity, knots, 2);
        var vector = ReadKnots(id, ids.Length, degree, spec, knots, 0, 1);
        ImmutableArray<double> weights = [];
        if (entity.FindRecord("RATIONAL_B_SPLINE_CURVE") is { } rational)
        {
            var result = ImmutableArray.CreateBuilder<double>(ids.Length);
            AddWeights(id, rational.Parameters.ElementAtOrDefault(0), ids.Length, result);
            weights = result.MoveToImmutable();
        }
        return new(degree, points.MoveToImmutable(), weights, vector, spec,
            EnumName(definition.ElementAtOrDefault(offset + 2)) switch
            {
                "POLYLINE_FORM" => StepSplineCurveForm.PolylineForm,
                "CIRCULAR_ARC" => StepSplineCurveForm.CircularArc,
                "ELLIPTIC_ARC" => StepSplineCurveForm.EllipticArc,
                "PARABOLIC_ARC" => StepSplineCurveForm.ParabolicArc,
                "HYPERBOLIC_ARC" => StepSplineCurveForm.HyperbolicArc,
                _ => StepSplineCurveForm.Unspecified,
            },
            ReadLogical(definition.ElementAtOrDefault(offset + 3)), ReadLogical(definition.ElementAtOrDefault(offset + 4)));
    }

    private StepSplineSurfaceRecord ReadSplineSurfaceCore(ulong id)
    {
        var entity = Entity(id);
        var (definition, knots, offset) = SplineParameters(entity, surface: true);
        var degreeU = ReadDegree(id, definition.ElementAtOrDefault(offset));
        var degreeV = ReadDegree(id, definition.ElementAtOrDefault(offset + 1));
        var rows = ReadList(id, definition.ElementAtOrDefault(offset + 2), "control net");
        var countU = rows.Length;
        var countV = countU == 0 ? 0 : ReadList(id, rows[0], "control row").Length;
        if (countV == 0 || (long)countU * countV > MaxControlPoints)
            throw new StepGeometryDataException(id, "The spline control net dimensions are out of range.");
        var points = ImmutableArray.CreateBuilder<Coordinate3>(countU * countV);
        var space = ReadSpace(null);
        foreach (var row in rows)
        {
            var ids = ReadList(id, row, "control row");
            if (ids.Length != countV)
                throw new StepGeometryDataException(id, "The spline control net has inconsistent row lengths.");
            AddPoints(entity, ids, space, points);
        }

        var spec = KnotSpecification(entity, knots, 4);
        var knotsU = ReadKnots(id, countU, degreeU, spec, knots, 0, 2);
        var knotsV = ReadKnots(id, countV, degreeV, spec, knots, 1, 3);
        ImmutableArray<double> weights = [];
        if (entity.FindRecord("RATIONAL_B_SPLINE_SURFACE") is { } rational)
        {
            var weightRows = ReadList(id, rational.Parameters.ElementAtOrDefault(0), "weight grid");
            if (weightRows.Length != countU)
                throw new StepGeometryDataException(id, "Spline weights do not match the control net.");
            var result = ImmutableArray.CreateBuilder<double>(points.Count);
            foreach (var row in weightRows)
                AddWeights(id, row, countV, result);
            weights = result.MoveToImmutable();
        }
        return new(degreeU, degreeV, countU, countV, points.MoveToImmutable(), weights, knotsU, knotsV, spec,
            EnumName(definition.ElementAtOrDefault(offset + 3)) switch
            {
                "PLANE_SURF" => StepSplineSurfaceForm.Plane,
                "CYLINDRICAL_SURF" => StepSplineSurfaceForm.Cylinder,
                "CONICAL_SURF" => StepSplineSurfaceForm.Cone,
                "SPHERICAL_SURF" => StepSplineSurfaceForm.Sphere,
                "TOROIDAL_SURF" => StepSplineSurfaceForm.Torus,
                "SURF_OF_REVOLUTION" => StepSplineSurfaceForm.Revolution,
                "RULED_SURF" => StepSplineSurfaceForm.Ruled,
                "GENERALISED_CONE" => StepSplineSurfaceForm.GeneralizedCone,
                "QUADRIC_SURF" => StepSplineSurfaceForm.Quadric,
                "SURF_OF_LINEAR_EXTRUSION" => StepSplineSurfaceForm.LinearExtrusion,
                _ => StepSplineSurfaceForm.Unspecified,
            },
            ReadLogical(definition.ElementAtOrDefault(offset + 4)), ReadLogical(definition.ElementAtOrDefault(offset + 5)),
            ReadLogical(definition.ElementAtOrDefault(offset + 6)));
    }

    private static (ImmutableArray<StepParameter> Definition, ImmutableArray<StepParameter> Knots, int Offset)
        SplineParameters(StepEntity entity, bool surface)
    {
        var kind = surface ? "SURFACE" : "CURVE";
        var basis = $"B_SPLINE_{kind}";
        var explicitKnots = $"{basis}_WITH_KNOTS";
        if (entity.Records.Length > 1)
        {
            var definition = entity.FindRecord(basis) ??
                throw new StepGeometryDataException(entity.Id, $"The complex instance has no {basis} component.");
            return (definition.Parameters, entity.FindRecord(explicitKnots)?.Parameters ?? default, 0);
        }
        var values = entity.Parameters;
        if (entity.Name == explicitKnots)
        {
            var firstKnot = surface ? 8 : 6;
            return (values, values[Math.Min(firstKnot, values.Length)..], 1);
        }
        if (entity.Name == $"BEZIER_{kind}" || entity.Name == $"UNIFORM_{kind}" || entity.Name == $"QUASI_UNIFORM_{kind}")
            return (values, default, 1);
        throw Unsupported(entity, $"B-spline {kind.ToLowerInvariant()}");
    }

    private static StepKnotSpecification KnotSpecification(StepEntity entity, ImmutableArray<StepParameter> knots, int index)
    {
        if (knots.IsDefault)
        {
            if (entity.FindRecord("BEZIER_CURVE") is not null || entity.FindRecord("BEZIER_SURFACE") is not null)
                return StepKnotSpecification.PiecewiseBezier;
            return entity.FindRecord("UNIFORM_CURVE") is not null || entity.FindRecord("UNIFORM_SURFACE") is not null
                ? StepKnotSpecification.Uniform : StepKnotSpecification.QuasiUniform;
        }
        return EnumName(knots.ElementAtOrDefault(index)) switch
        {
            "UNIFORM_KNOTS" => StepKnotSpecification.Uniform,
            "QUASI_UNIFORM_KNOTS" => StepKnotSpecification.QuasiUniform,
            "PIECEWISE_BEZIER_KNOTS" => StepKnotSpecification.PiecewiseBezier,
            _ => StepKnotSpecification.Unspecified,
        };
    }

    private static StepKnotVector ReadKnots(ulong id, int count, int degree, StepKnotSpecification spec,
        ImmutableArray<StepParameter> parameters, int multiplicityIndex, int knotIndex)
    {
        if (parameters.IsDefault)
            return ImpliedKnots(id, count, degree, spec);

        var knots = ReadList(id, parameters.ElementAtOrDefault(knotIndex), "knots");
        var copies = ReadList(id, parameters.ElementAtOrDefault(multiplicityIndex), "knot multiplicities");
        var remaining = count + degree + 1;
        if (knots.Length != copies.Length || knots.Length < 2 || knots.Length > remaining)
            throw new StepGeometryDataException(id, "Each knot needs a multiplicity and two distinct knots are required.");
        var values = ImmutableArray.CreateBuilder<double>(knots.Length);
        var multiplicities = ImmutableArray.CreateBuilder<int>(knots.Length);
        for (var i = 0; i < knots.Length; i++)
        {
            var value = ReadNumber(id, knots[i]);
            if (copies[i].AsInteger() is not (>= 1 and var repeated) || repeated > degree + 1 || repeated > remaining ||
                (values.Count > 0 && value < values[^1]))
                throw new StepGeometryDataException(id, "The knot multiplicities or ordering are invalid.");
            var repeat = (int)repeated;
            remaining -= repeat;
            if (values.Count > 0 && value == values[^1])
            {
                multiplicities[^1] += repeat;
                if (multiplicities[^1] > degree + 1)
                    throw new StepGeometryDataException(id, "The combined knot multiplicity exceeds the degree plus one.");
            }
            else
            {
                values.Add(value);
                multiplicities.Add(repeat);
            }
        }
        if (remaining != 0 || values.Count < 2)
            throw new StepGeometryDataException(id, "The knot vector does not match the control count.");
        return new(values.ToImmutable(), multiplicities.ToImmutable());
    }

    private static StepKnotVector ImpliedKnots(ulong id, int count, int degree, StepKnotSpecification spec)
    {
        if (count <= degree)
            throw new StepGeometryDataException(id, "There are too few spline control points.");
        var bezier = spec == StepKnotSpecification.PiecewiseBezier;
        var uniform = spec == StepKnotSpecification.Uniform;
        if (bezier && (count - 1) % degree != 0)
            throw new StepGeometryDataException(id, "The Bézier control count cannot form whole spans.");
        var length = uniform ? count + degree + 1 : (bezier ? (count - 1) / degree : count - degree) + 1;
        var values = ImmutableArray.CreateBuilder<double>(length);
        var copies = ImmutableArray.CreateBuilder<int>(length);
        for (var i = 0; i < length; i++)
        {
            values.Add(uniform ? i - degree : i);
            copies.Add(uniform ? 1 : i == 0 || i == length - 1 ? degree + 1 : bezier ? degree : 1);
        }
        return new(values.MoveToImmutable(), copies.MoveToImmutable());
    }

    private static int ReadDegree(ulong id, StepParameter? parameter) =>
        parameter?.AsInteger() is >= 1 and <= MaxSplineDegree and var degree ? (int)degree :
            throw new StepGeometryDataException(id, $"Expected a spline degree between one and {MaxSplineDegree}.");

    private void AddPoints(StepEntity entity, ImmutableArray<StepParameter> ids, Space space, ImmutableArray<Coordinate3>.Builder points)
    {
        foreach (var param in ids)
            points.Add(ReadPoint(Reference(entity.Id, param, "control point"), space));
    }

    private static void AddWeights(ulong id, StepParameter? parameter, int count, ImmutableArray<double>.Builder result)
    {
        var weights = ReadList(id, parameter, "spline weights");
        if (weights.Length != count)
            throw new StepGeometryDataException(id, "Spline weights do not match the control points.");
        foreach (var param in weights)
        {
            var weight = ReadNumber(id, param);
            if (!(weight > 0))
                throw new StepGeometryDataException(id, "Spline weights must be positive.");
            result.Add(weight);
        }
    }

    private static ImmutableArray<StepParameter> ReadList(ulong id, StepParameter? parameter, string role) =>
        parameter is StepParameter.List list ? list.Items : throw new StepGeometryDataException(id, $"Expected a list for the {role}.");

    private static string? EnumName(StepParameter? parameter) => (parameter as StepParameter.Enumeration)?.Name;

    private static StepLogical ReadLogical(StepParameter? parameter) => parameter?.AsBoolean() switch
    {
        true => StepLogical.True,
        false => StepLogical.False,
        null => StepLogical.Unknown,
    };
}
