// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve, surface, polygon, and vertex mapping in step-export/src/map.rs.

using System.Collections.Concurrent;
using System.Collections.Immutable;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int MaxFileGeometryDepth = 64;
    private static readonly Vector3d FileXAxis = new(1, 0, 0);
    private readonly ConcurrentDictionary<ulong, ISurface3d> _fileSurfaces = new();

    /// <summary>Resolves the local spatial geometry of the bodies in a parsed STEP file.</summary>
    /// <param name="exchange">The parsed Part 21 exchange.</param>
    /// <returns>The mapped bodies and individual topology and geometry failures.</returns>
    /// <remarks>Angles are in radians. The mapping preserves the authored incidences and endpoint order.</remarks>
    /// <exception cref="ArgumentNullException">The exchange is null.</exception>
    public static StepMappedFile ReadFileGeometry(StepExchange exchange)
    {
        var records = new StepGeometryRecordReader(exchange);
        var topology = records.ReadFileTopology(out var usedFaceFallback);
        var bodies = ImmutableArray.CreateBuilder<StepMappedFileBody>();
        var failures = topology.Failures.ToBuilder();
        var readers = new Dictionary<StepFileUnits, StepGeometryReader>();
        foreach (var body in topology.Bodies)
        {
            try
            {
                MapBody(body, topology.BodyUnits[body.Id]);
            }
            catch (Exception exception) when (IsImportFailure(exception))
            {
                if (!usedFaceFallback)
                    failures.Add(new(body.Id, exchange.Entities[body.Id].Name, exception.Message));
            }
        }

        if (bodies.Count == 0 && !usedFaceFallback)
        {
            foreach (var face in records.FileFallbackFaces())
            {
                try
                {
                    var units = topology.RepresentationContexts.TryGetValue(face.Id, out var context)
                        ? StepFileUnitReader.Read(exchange, context) : topology.FallbackUnits;
                    MapBody(records.ReadTopologyBody(face.Id), units);
                }
                catch (Exception exception) when (IsImportFailure(exception))
                {
                    // Only the first pass reports failures. This pass recovers any usable standalone sheets.
                }
            }
        }

        // Both discovery passes visit source IDs in ascending order.
        var mapped = bodies.ToImmutable();
        var index = mapped.Length == topology.Bodies.Length && mapped.Select(body => body.Topology).SequenceEqual(topology.Bodies)
            ? topology.ParameterCurves
            : records.IndexFileParameterCurves(mapped.Select(body => (body.Topology, body.Units)));
        return new(topology, mapped, [.. failures
            .OrderBy(static failure => !StepGeometryRecordReader.TryGetTopologyBodyKind(failure.EntityType, out _))
            .ThenBy(static failure => failure.Id)])
        {
            ParameterCurves = index,
        };

        void MapBody(StepTopologyBody body, StepFileUnits units)
        {
            if (!readers.TryGetValue(units, out var reader))
            {
                StepRepresentationContext context = new(units.MillimetersPerLengthUnit, units.RadiansPerAngleUnit,
                    units.DistanceUncertaintyMillimeters);
                readers.Add(units, reader = new(exchange, context, protectedEdgeEnds: null));
            }
            bodies.Add(reader.MapFileBody(body, units));
        }
    }

    private StepMappedFileBody MapFileBody(StepTopologyBody body, StepFileUnits units)
    {
        var vertices = ImmutableSortedDictionary.CreateBuilder<ulong, Point3d>();
        foreach (var vertex in body.Vertices)
            vertices.Add(vertex.Id, ReadPoint(vertex.PointId));
        var edges = ImmutableSortedDictionary.CreateBuilder<ulong, StepMappedFileEdge>();
        foreach (var edge in body.Edges)
        {
            var (curve, reversed) = ReadFileBasisCurve(edge.CurveId, forEdge: true);
            var sense = edge.SameSense ^ reversed;
            var (first, last) = FileEdgeParameters(edge.Id, curve, vertices[edge.StartVertexId], vertices[edge.EndVertexId],
                edge.StartVertexId == edge.EndVertexId, sense);
            edges.Add(edge.Id, new(edge, curve, sense, first, last));
        }

        var surfaces = ImmutableSortedDictionary.CreateBuilder<ulong, ISurface3d>();
        var polygonEdges = ImmutableArray.CreateBuilder<StepMappedPolygonEdge>();
        var polygonPairs = new HashSet<(ulong Low, ulong High)>();
        foreach (var face in body.Faces)
        {
            StepTopologyLoop.Polygon? planeLoop = null;
            foreach (var bound in face.Bounds)
            {
                if (bound.Loop is not StepTopologyLoop.Polygon polygon)
                    continue;
                planeLoop ??= polygon;
                var points = polygon.PointIds;
                if (points.Length < 3)
                    throw new StepGeometryException(polygon.Id, "A polygon loop requires at least three points.");
                for (var i = 0; i < points.Length; i++)
                {
                    var a = points[i];
                    var b = points[(i + 1) % points.Length];
                    var low = Math.Min(a, b);
                    var high = Math.Max(a, b);
                    if (low == high || !polygonPairs.Add((low, high)))
                        continue;
                    var direction = vertices[high].OffsetFrom(vertices[low]);
                    if (!(direction.Length > 0))
                        throw new StepGeometryException(polygon.Id, "A polygon segment has coincident endpoints.");
                    polygonEdges.Add(new(low, high, new(vertices[low], direction)));
                }
            }
            var support = face.SurfaceId is ulong id ? ReadMappedFileSurface(id) :
                planeLoop is { } loop ? FilePolygonPlane(loop, vertices) :
                throw new NotSupportedException($"STEP face #{face.Id} needs a polygon to infer its support.");
            surfaces.Add(face.Id, support);
        }
        return new(body, units, vertices.ToImmutable(), edges.ToImmutable(), polygonEdges.ToImmutable(), surfaces.ToImmutable());
    }

    private (ICurve3d Curve, bool Reversed) ReadFileBasisCurve(ulong id, bool forEdge)
    {
        var reversed = false;
        for (var depth = 0; depth <= MaxFileGeometryDepth; depth++)
        {
            var entity = RequireEntity(id);
            if (entity.Records.Length == 1)
            {
                switch (entity.Name)
                {
                    case "TRIMMED_CURVE":
                        reversed ^= forEdge && !ReadBoolean(entity, 4);
                        id = ReferenceAt(entity, 1, "curve basis");
                        continue;
                    case "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE":
                    case "BOUNDED_SURFACE_CURVE" when forEdge:
                        id = ReferenceAt(entity, 1, "spatial curve");
                        continue;
                    case "LINE" or "CIRCLE" or "ELLIPSE":
                        return (ReadFileAnalyticCurve(id), reversed);
                    case "POLYLINE":
                        var points = CoordinateConversion.Read(ReadData(() => _geometryRecords.ReadPolyline(id)));
                        var knots = new double[points.Length + 2];
                        for (var i = 0; i < points.Length; i++)
                            knots[i + 1] = i;
                        knots[^1] = points.Length - 1;
                        return (BSplineCurve.FromControlNet(1, points, knots), reversed);
                }
            }
            if (entity.FindRecord("B_SPLINE_CURVE") is not null ||
                entity.Name is "B_SPLINE_CURVE_WITH_KNOTS" or "UNIFORM_CURVE" or "QUASI_UNIFORM_CURVE" or "BEZIER_CURVE")
                return (BuildSplineCurve(id, ReadData(() => _geometryRecords.ReadFileSplineCurve(id))), reversed);
            throw new NotSupportedException($"STEP instance #{id} has no supported file curve representation.");
        }
        throw new StepGeometryException(id, "The file curve definitions are nested too deeply.");
    }

    private ICurve3d ReadFileAnalyticCurve(ulong id) => ReadData(() => _geometryRecords.ReadAnalyticCurve(id)) switch
    {
        StepAnalyticCurveRecord.Line line => new Line3d(CoordinateConversion.Read(line.Origin), FileVector(id, line.Vector)),
        StepAnalyticCurveRecord.Circle circle => new Circle3d(FileFrame(id, circle.Placement), circle.Radius),
        StepAnalyticCurveRecord.Ellipse ellipse => new Ellipse3d(FileFrame(id, ellipse.Placement), ellipse.FirstSemiaxis, ellipse.SecondSemiaxis),
        _ => throw new NotSupportedException($"STEP instance #{id} has no supported file analytic curve."),
    };

    private ISurface3d ReadMappedFileSurface(ulong id) => _fileSurfaces.GetOrAdd(id, ReadFileSurfaceCore);

    private ISurface3d ReadFileSurfaceCore(ulong id)
    {
        var entity = RequireEntity(id);
        if (entity.FindRecord("B_SPLINE_SURFACE") is not null ||
            entity.Name is "B_SPLINE_SURFACE_WITH_KNOTS" or "UNIFORM_SURFACE" or "QUASI_UNIFORM_SURFACE" or "BEZIER_SURFACE")
            return BuildSplineSurface(id, ReadData(() => _geometryRecords.ReadFileSplineSurface(id)));
        if (entity.Name == "SURFACE_OF_REVOLUTION")
        {
            var sweep = ReadData(() => _geometryRecords.ReadRevolution(id));
            var profile = ReadFileBasisCurve(sweep.ProfileId, forEdge: false).Curve;
            var axis = sweep.Axis.Direction is { } direction ? FileUnit(id, CoordinateConversion.ReadVector(direction)) : UnitZ;
            return new PlacedRevolutionSurface3d(profile, CoordinateConversion.Read(sweep.Axis.Origin), axis, Transform3d.Identity);
        }
        if (entity.Name == "SURFACE_OF_LINEAR_EXTRUSION")
        {
            var sweep = ReadData(() => _geometryRecords.ReadExtrusion(id));
            var profile = ReadFileBasisCurve(sweep.ProfileId, forEdge: false).Curve;
            return new LinearExtrusionSurface3d(profile, FileVector(id, sweep.Vector));
        }
        var surface = ReadData(() => _geometryRecords.ReadAnalyticSurface(id));
        var frame = FileFrame(id, surface.Placement);
        return surface switch
        {
            StepAnalyticSurfaceRecord.Plane => new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis),
            StepAnalyticSurfaceRecord.Cylinder cylinder => new CylinderSurface3d(frame, cylinder.Radius),
            StepAnalyticSurfaceRecord.Cone cone when cone.HalfAngleRadians > 0 => new ConeSurface3d(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            StepAnalyticSurfaceRecord.Sphere sphere => new SphereSurface3d(frame, sphere.Radius),
            StepAnalyticSurfaceRecord.Torus { SelectOuter: null } torus when torus.MajorRadius > torus.MinorRadius =>
                new TorusSurface3d(frame, torus.MajorRadius, torus.MinorRadius),
            StepAnalyticSurfaceRecord.Torus { SelectOuter: null, MajorRadius: > 0 } torus =>
                new ToroidalSurface3d(frame, torus.MajorRadius, torus.MinorRadius),
            _ => throw new NotSupportedException($"STEP instance #{id} has no supported file surface representation."),
        };
    }

    private static Vector3d FileVector(ulong id, StepVectorRecord vector)
    {
        var direction = FileUnit(id, CoordinateConversion.ReadVector(vector.Orientation));
        var magnitude = vector.Magnitude * vector.Scale.X;
        if (!(magnitude > 0 && double.IsFinite(magnitude)))
            throw new StepGeometryException(id, "A file vector requires a positive finite length.");
        return direction.Scale(magnitude);
    }

    private static Vector3d FileUnit(ulong id, Vector3d vector) =>
        vector.TryNormalizeDirection(out var direction) ? direction : throw new StepGeometryException(id, "The direction is degenerate.");

    private static Frame3d FileFrame(ulong id, StepPlacementRecord placement)
    {
        var z = placement.Axis is { } axis ? FileUnit(id, CoordinateConversion.ReadVector(axis)) : UnitZ;
        var hint = placement.ReferenceDirection is { } direction ? CoordinateConversion.ReadVector(direction) : z == FileXAxis ? UnitZ : FileXAxis;
        return FileFrame(id, CoordinateConversion.Read(placement.Origin), z, hint);
    }

    private static Frame3d FileFrame(ulong id, Point3d origin, Vector3d z, Vector3d reference)
    {
        if (!reference.Subtract(z.Scale(reference.Dot(z))).TryNormalizeDirection(out var x))
        {
            var seed = Math.Abs(z.X) < .9 ? FileXAxis : new Vector3d(0, 1, 0);
            x = FileUnit(id, seed.Subtract(z.Scale(seed.Dot(z))));
        }
        return Frame3d.TryReadOrthonormalAxes(origin, x, z.Cross(x), out var frame) ? frame :
            throw new StepGeometryException(id, "The placement does not form a finite orthonormal frame.");
    }

    private static PlanarSurface3d FilePolygonPlane(StepTopologyLoop.Polygon loop,
        ImmutableSortedDictionary<ulong, Point3d>.Builder points)
    {
        var polygon = loop.PointIds;
        var normal = default(Vector3d);
        var origin = points[polygon[0]];
        for (var i = 0; i < polygon.Length; i++)
        {
            var a = points[polygon[i]].OffsetFrom(origin);
            var b = points[polygon[(i + 1) % polygon.Length]].OffsetFrom(origin);
            normal = normal.Add(a.Cross(b));
        }
        var z = FileUnit(loop.Id, normal);
        var frame = FileFrame(loop.Id, origin, z, points[polygon[1]].OffsetFrom(origin));
        return new(origin, frame.XAxis, frame.YAxis);
    }
}
