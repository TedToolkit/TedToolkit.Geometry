using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable planar piece of a bounded curve or projected outline.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Segment), "segment")]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Spline), "spline")]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Point), "point")]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Circle), "circle")]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Arc), "arc")]
[JsonDerivedType(typeof(PlanarCurvePieceRecord.Ellipse), "ellipse")]
public abstract record PlanarCurvePieceRecord
{
    /// <summary>Stores an analytic or single free-form profile segment.</summary>
    public sealed record Segment(ProfileSegmentRecord Geometry) : PlanarCurvePieceRecord;

    /// <summary>Stores an isolated planar point.</summary>
    public sealed record Point(Coordinate2 Position) : PlanarCurvePieceRecord;

    /// <summary>Stores a circle by its center and radius.</summary>
    public sealed record Circle(Coordinate2 Center, double Radius) : PlanarCurvePieceRecord;

    /// <summary>Stores a counterclockwise outline arc, including its original or snapped endpoints.</summary>
    public sealed record Arc(Coordinate2 Center, Coordinate2 Start, Coordinate2 End) : PlanarCurvePieceRecord;

    /// <summary>Stores a full ellipse and its principal axes.</summary>
    public sealed record Ellipse(Coordinate2 Center, Coordinate2 MajorEnd, double MinorRadius) : PlanarCurvePieceRecord;

    /// <summary>Stores a spline as controls or interpolation points, with optional explicit knots and weights.</summary>
    public sealed record Spline(int Degree, ImmutableArray<double> Knots, ImmutableArray<Coordinate2> Controls,
        ImmutableArray<double> Weights) : PlanarCurvePieceRecord
    {
        /// <summary>Gets whether the points are fitted through, instead of treated as controls.</summary>
        [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
        public bool UsesFitPoints { get; init; }

        /// <summary>Gets whether the curve closes periodically.</summary>
        [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
        public bool IsPeriodic { get; init; }
    }
}
