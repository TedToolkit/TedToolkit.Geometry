using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable vertex with the signed bulge of the departing edge.</summary>
public readonly record struct BulgedPathVertexRecord(Coordinate2 Point, double Bulge);

/// <summary>The ordered corners of an export enclosure.</summary>
public readonly record struct PlanarExportBoundsRecord(Coordinate2 Min, Coordinate2 Max);

/// <summary>One planar shape in portable export coordinates.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Line), "line")]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Circle), "circle")]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Arc), "arc")]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Ellipse), "ellipse")]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Spline), "spline")]
[JsonDerivedType(typeof(PlanarPathShapeRecord.Polyline), "bulged-polyline")]
public abstract record PlanarPathShapeRecord
{
    /// <summary>A line with its original coordinates.</summary>
    public sealed record Line(Coordinate2 Start, Coordinate2 End) : PlanarPathShapeRecord;

    /// <summary>A full circular support.</summary>
    public sealed record Circle(Coordinate2 Center, double Radius) : PlanarPathShapeRecord;

    /// <summary>A counterclockwise circular arc in degrees modulo one turn.</summary>
    public sealed record Arc(Coordinate2 Center, double Radius, double StartDegrees, double EndDegrees) : PlanarPathShapeRecord;

    /// <summary>An ellipse with counterclockwise parameters in radians.</summary>
    public sealed record Ellipse(Coordinate2 Center, Coordinate2 MajorSemiAxis, double AxisRatio,
        double StartAngleRadians, double EndAngleRadians) : PlanarPathShapeRecord;

    /// <summary>A clamped polynomial or rational spline with its original controls.</summary>
    public sealed record Spline(int Degree, ImmutableArray<double> Knots, ImmutableArray<Coordinate2> Controls,
        ImmutableArray<double> Weights) : PlanarPathShapeRecord;

    /// <summary>A bulged run with an explicit closing flag.</summary>
    public sealed record Polyline(ImmutableArray<BulgedPathVertexRecord> Vertices, bool Closed) : PlanarPathShapeRecord;
}
