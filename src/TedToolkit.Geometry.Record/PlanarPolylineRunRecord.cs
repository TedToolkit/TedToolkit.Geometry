using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>One portable planar polyline run. A closed run joins its last point to its first.</summary>
public readonly record struct PlanarPolylineRunRecord(ImmutableArray<Coordinate2> Points, bool Closed);
