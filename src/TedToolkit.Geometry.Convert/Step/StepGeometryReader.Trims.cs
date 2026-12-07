// Adapts SolidCore's solidcore-step/src/read.rs and topology/swept.rs trim handling. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    internal const int MaxGeometryDepth = StepGeometryRecordReader.MaxGeometryDepth;

    /// <summary>Reads an analytic, spline, polyline, trimmed, replicated, offset or surface-associated STEP curve.</summary>
    /// <param name="id">The curve instance ID.</param>
    /// <param name="openConicInterval">An optional kernel interval for any open conic basis.</param>
    /// <returns>The evaluated curve in millimeters, using its original parameter scale.</returns>
    /// <exception cref="StepGeometryException">The geometry, spline data, or trim selections are invalid.</exception>
    /// <exception cref="NotSupportedException">The kind has no supported STEP reader.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The open conic interval is invalid.</exception>
    public ICurve3d ReadCurve(ulong id, ParameterInterval? openConicInterval = null) => ReadCurve(id, openConicInterval, 0);

    /// <summary>Reads an analytic, spline, swept, offset, rectangular-trimmed or supported replicated STEP surface.</summary>
    /// <param name="id">The surface instance ID.</param>
    /// <returns>The surface with coordinates in millimeters and angular parameters in radians.</returns>
    /// <remarks>Replicas retain the parent chart and parameter units. Planes, cylinders and cones accept
    /// proper rigid placements. Spheres, toroidal surfaces, B-splines and sweeps with a circular, elliptic, hyperbolic,
    /// parabolic, straight, polyline or B-spline profile also accept a positive uniform scale. Hyperbolic and
    /// parabolic sweep profiles retain their finite parameter intervals.</remarks>
    /// <exception cref="StepGeometryException">The geometry, spline data, or trim information is invalid.</exception>
    /// <exception cref="NotSupportedException">The kind has no supported STEP reader.</exception>
    public ISurface3d ReadSurface(ulong id) => ReadSurface(id, 0);

    private ICurve3d ReadCurve(ulong id, ParameterInterval? openConicInterval, int depth, Vector2d? chartScale = null)
    {
        if (depth > MaxGeometryDepth)
            throw new StepGeometryException(id, "The curve definitions are nested too deeply.");
        var entity = RequireEntity(id);
        if (entity.Records.Length > 1 || entity.Name is "B_SPLINE_CURVE_WITH_KNOTS" or "BEZIER_CURVE" or "UNIFORM_CURVE" or "QUASI_UNIFORM_CURVE")
            return ReadSplineCurve(entity, chartScale);
        return entity.Name switch
        {
            "POLYLINE" => ReadPolyline(entity, chartScale),
            "TRIMMED_CURVE" => ReadTrimmedCurve(entity, openConicInterval, depth, chartScale),
            "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE" when chartScale is null =>
                ReadSurfaceCurve(entity, openConicInterval, depth),
            "OFFSET_CURVE_3D" when chartScale is null => ReadOffsetCurve(entity, openConicInterval, depth),
            "CURVE_REPLICA" when chartScale is null => ReadCurveReplica(entity, openConicInterval, depth),
            _ => ReadAnalyticCurve(entity, openConicInterval, chartScale),
        };
    }

    private ISurface3d ReadSurface(ulong id, int depth)
    {
        if (depth > MaxGeometryDepth)
            throw new StepGeometryException(id, "The surface definitions are nested too deeply.");
        return _surfaces.GetOrAdd(id, static (key, state) => state.Reader.ReadSurfaceEntity(key, state.Depth), (Reader: this, Depth: depth));
    }

    private ISurface3d ReadSurfaceEntity(ulong id, int depth)
    {
        var entity = RequireEntity(id);
        if (entity.Records.Length > 1 || entity.Name is "B_SPLINE_SURFACE_WITH_KNOTS" or "BEZIER_SURFACE" or "UNIFORM_SURFACE" or "QUASI_UNIFORM_SURFACE")
            return ReadSplineSurface(entity);
        return entity.Name switch
        {
            "RECTANGULAR_TRIMMED_SURFACE" => ReadRectangularTrim(entity, depth),
            "SURFACE_OF_REVOLUTION" => ReadRevolvedSurface(entity, depth),
            "SURFACE_OF_LINEAR_EXTRUSION" => ReadExtrudedSurface(entity, depth),
            "OFFSET_SURFACE" => ReadOffsetSurface(entity, depth),
            "SURFACE_REPLICA" => ReadSurfaceReplica(entity, depth),
            _ => ReadAnalyticSurface(id),
        };
    }

    private StepTrimmedCurve ReadTrimmedCurve(StepEntity entity, ParameterInterval? openConicInterval, int depth, Vector2d? chartScale)
    {
        var record = ReadData(() => _geometryRecords.ReadTrimmedCurve(entity.Id, ParameterUnits(chartScale)));
        var basis = ReadCurve(record.BasisId, openConicInterval, depth + 1, chartScale);
        var periodic = IsPeriodicConic(basis);
        var trim1 = ConvertTrimSelections(record.Trim1);
        var trim2 = ConvertTrimSelections(record.Trim2);
        var sense = record.SenseAgreement;
        var preference = record.Preference switch
        {
            StepTrimSelectorPreference.Cartesian => StepTrimPreference.Cartesian,
            StepTrimSelectorPreference.Parameter => StepTrimPreference.Parameter,
            _ => StepTrimPreference.Unspecified,
        };

        if (openConicInterval is null && basis is Parabola3d or Hyperbola3d)
        {
            var range = new ParameterInterval(basis.DomainStart, basis.DomainEnd);
            foreach (var parameter in trim1.Concat(trim2).OfType<StepTrimSelection.Parameter>())
                range = range.Include(parameter.Value);
            basis = basis is Parabola3d parabola ? parabola.WithDomain(range) : ((Hyperbola3d)basis).WithDomain(range);
        }

        var first = ResolveTrim(entity.Id, basis, trim1, preference, chartScale.HasValue);
        var last = ResolveTrim(entity.Id, basis, trim2, preference, chartScale.HasValue);
        if (periodic)
        {
            var delta = sense ? last - first : first - last;
            if (!double.IsFinite(delta))
                throw new StepGeometryException(entity.Id, "The trim angle difference exceeds the finite range.");
            var sweep = delta % Math.Tau;
            if (sweep < 0)
                sweep += Math.Tau;
            if (sweep == 0 && delta != 0)
                sweep = Math.Tau;
            last = sense ? first + sweep : first - sweep;
        }
        var interval = new ParameterInterval(first, last);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)) ||
            (!periodic && (interval.Min < basis.DomainStart || interval.Max > basis.DomainEnd)))
            throw new StepGeometryException(entity.Id, "The trim interval is empty or outside the basis domain.");
        return new(basis, interval, trim1, trim2, sense, preference);
    }

    private static ImmutableArray<StepTrimSelection> ConvertTrimSelections(ImmutableArray<StepTrimRecord> values) =>
        values.Select<StepTrimRecord, StepTrimSelection>(static value => value switch
        {
            StepTrimRecord.Cartesian point => new StepTrimSelection.Cartesian(CoordinateConversion.Read(point.Point)),
            StepTrimRecord.Parameter parameter => new StepTrimSelection.Parameter(parameter.Value),
            _ => throw new NotSupportedException(),
        }).ToImmutableArray();

    private double ResolveTrim(ulong id, ICurve3d basis, ImmutableArray<StepTrimSelection> selections,
        StepTrimPreference preference, bool inParameterChart)
    {
        if (preference == StepTrimPreference.Cartesian && TryCartesian(out var projected))
            return projected;
        foreach (var selection in selections)
            if (selection is StepTrimSelection.Parameter parameter &&
                (IsPeriodicConic(basis) || basis.DomainStart <= parameter.Value && parameter.Value <= basis.DomainEnd))
                return parameter.Value;
        if (preference != StepTrimPreference.Cartesian && TryCartesian(out projected))
            return projected;
        throw new StepGeometryException(id, "No trim selection locates a point on the basis curve.");

        bool TryCartesian(out double parameter)
        {
            foreach (var selection in selections)
                if (selection is StepTrimSelection.Cartesian cartesian)
                {
                    var tolerance = Math.Max(inParameterChart ? 1e-12 : Context.DistanceUncertaintyMillimeters ?? 1e-7,
                        cartesian.Point.MaximumMagnitude * 4e-15);
                    if (ProjectTrimPoint(basis, cartesian.Point, tolerance) is double value)
                    {
                        parameter = value;
                        return true;
                    }
                }
            parameter = 0;
            return false;
        }
    }

    private static double? ProjectTrimPoint(ICurve3d basis, Point3d point, double tolerance, ParameterInterval? window = null)
    {
        basis = SpatialBasis(basis);
        if (basis is StepCurveReplica replica)
        {
            var parentPoint = replica.ToParent(point);
            var parentTolerance = replica.ToParentDistance(tolerance);
            return parentPoint.IsFinite && double.IsFinite(parentTolerance) && parentTolerance > 0
                ? ProjectTrimPoint(replica.Parent, parentPoint, parentTolerance, window)
                : null;
        }
        if (basis is StepTrimmedCurve trimmed)
        {
            var interval = window ?? trimmed.Interval;
            var mapped = new ParameterInterval(trimmed.MapParameter(interval.Min), trimmed.MapParameter(interval.Max));
            return ProjectTrimPoint(trimmed.Basis, point, tolerance, mapped) is double value ? trimmed.MapParameter(value) : null;
        }
        if (basis is Line3d line)
        {
            if (!line.Direction.TryNormalizeDirection(out var direction))
                return null;
            var t = point.OffsetFrom(line.Origin).Dot(direction) / line.Direction.Length;
            return double.IsFinite(t) && (window is null || window.Value.Min <= t && t <= window.Value.Max) &&
                line.Evaluate(t).OffsetFrom(point).Length <= tolerance ? t : null;
        }
        var solutions = basis.SolvePoint(point, new(CurvePointQuery.Intersect, tolerance, SingleResult: true), window);
        return solutions.Length == 0 ? null : solutions[0].Parameters.Min;
    }

    private static ICurve3d SpatialBasis(ICurve3d curve)
    {
        while (curve is StepSurfaceCurve surfaceCurve)
            curve = surfaceCurve.SpatialCurve;
        return curve;
    }

    private static bool IsPeriodicConic(ICurve3d curve) => SpatialBasis(curve) switch
    {
        Circle3d or Ellipse3d => true,
        StepCurveReplica replica => IsPeriodicConic(replica.Parent),
        _ => false,
    };

    private StepRectangularTrimmedSurface ReadRectangularTrim(StepEntity entity, int depth)
    {
        var record = ReadData(() => _geometryRecords.ReadRectangularTrim(entity.Id));
        var basis = ReadSurface(record.BasisId, depth + 1);
        return new(basis, new(record.First.X, record.First.Y), new(record.Last.X, record.Last.Y), record.USense, record.VSense);
    }

    private static bool ReadBoolean(StepEntity entity, int index) =>
        entity.Parameters.ElementAtOrDefault(index)?.AsBoolean() ??
        throw new StepGeometryException(entity.Id, "Expected an explicit STEP orientation flag.");
}
