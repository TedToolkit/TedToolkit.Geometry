using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Describes how two bounded surface charts meet along an intersection curve.</summary>
public enum SurfaceIntersectionCurveKind
{
    /// <summary>The supporting surfaces cross along the curve.</summary>
    Crossing,
    /// <summary>The supporting surfaces share a tangent plane along the curve.</summary>
    Tangent,
    /// <summary>The curve bounds a common area of the surfaces.</summary>
    CoincidentBoundary,
    /// <summary>The supporting surfaces cross at a shallow angle.</summary>
    NearTangent,
}

/// <summary>A spatial section and both parameter-space lifts on the same curve interval.</summary>
/// <param name="Curve">The spatial section curve.</param>
/// <param name="FirstParameters">The parameter curve on the first spline chart.</param>
/// <param name="SecondParameters">The parameter curve on the second spline chart.</param>
/// <param name="FirstLiftDeviationBound">The model-space deviation bound for the first lift.</param>
/// <param name="SecondLiftDeviationBound">The model-space deviation bound for the second lift.</param>
/// <param name="Kind">The geometric classification of the section.</param>
public sealed record SurfaceSectionRecord(SplineCurveRecord Curve, UvCurveRecord FirstParameters,
    UvCurveRecord SecondParameters, double FirstLiftDeviationBound, double SecondLiftDeviationBound,
    SurfaceIntersectionCurveKind Kind);

/// <summary>The constant spatial and parameter curves of an isolated contact.</summary>
/// <param name="Curve">The degree-one spatial spline with both controls at the contact.</param>
/// <param name="FirstParameters">The degree-one spline at the first chart's contact coordinates.</param>
/// <param name="SecondParameters">The degree-one spline at the second chart's contact coordinates.</param>
/// <param name="Interval">The common natural spline interval [0, 1].</param>
public sealed record SurfaceTouchingCurveRecord(SplineCurveRecord Curve, SplineCurve2dRecord FirstParameters,
    SplineCurve2dRecord SecondParameters, TrimIntervalRecord Interval);

/// <summary>A spatial contact or common-region vertex and its coordinates on both charts.</summary>
/// <param name="Point">The point in model space.</param>
/// <param name="FirstParameters">Its coordinates on the first spline chart.</param>
/// <param name="SecondParameters">Its coordinates on the second spline chart.</param>
public readonly record struct SurfaceIntersectionSampleRecord(Coordinate3 Point, Coordinate2 FirstParameters,
    Coordinate2 SecondParameters);

/// <summary>A rectangular common region with its corresponding domain on each chart.</summary>
/// <param name="FirstDomain">The common rectangle on the first spline chart.</param>
/// <param name="SecondDomain">The corresponding rectangle on the second spline chart.</param>
public readonly record struct SurfaceIntersectionOverlapRecord(FaceDomainRecord FirstDomain, FaceDomainRecord SecondDomain);

/// <summary>The portable sections, contacts, and common regions of two bounded surface charts.</summary>
/// <param name="Curves">The spatial sections with both parameter curves.</param>
/// <param name="Points">The isolated contacts.</param>
/// <param name="Junctions">The tangent contacts where crossing branches meet.</param>
/// <param name="Overlaps">The common regions with rectangular domains on both charts.</param>
/// <param name="OverlapPolygons">The common affine regions with corresponding boundary vertices in both charts.
/// Each polygon lists its vertices counterclockwise in the first chart without repeating the closing vertex.</param>
public sealed record SurfaceIntersectionRecord(ImmutableArray<SurfaceSectionRecord> Curves,
    ImmutableArray<SurfaceIntersectionSampleRecord> Points, ImmutableArray<SurfaceIntersectionSampleRecord> Junctions,
    ImmutableArray<SurfaceIntersectionOverlapRecord> Overlaps,
    ImmutableArray<ImmutableArray<SurfaceIntersectionSampleRecord>> OverlapPolygons)
{
    /// <summary>Gets the constant curves for the isolated contacts, in <see cref="Points"/> order.</summary>
    /// <remarks>A default array indicates that the result contains no stored contact curves.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public ImmutableArray<SurfaceTouchingCurveRecord> TouchingCurves { get; init; }
}
