using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Three ordered orthonormal axes for a portable weighted point transform.</summary>
public readonly record struct FormTransformAxesRecord(Coordinate3 X, Coordinate3 Y, Coordinate3 Z);

/// <summary>An exact guide span in the spline-form parameter with homogeneous Bernstein controls.</summary>
public readonly record struct FormGuideBezierSpanRecord(TrimIntervalRecord Interval, ImmutableArray<HomogeneousCoordinate3> Controls);
