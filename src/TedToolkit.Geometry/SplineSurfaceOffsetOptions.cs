namespace TedToolkit.Geometry;

/// <summary>Controls surface classification, fitting degrees, and directional offset sampling.</summary>
/// <param name="DegreeU">The positive degree for interpolation in U and profiles varying in U.</param>
/// <param name="DegreeV">The positive degree for interpolation in V and profiles varying in V.</param>
/// <param name="ClassificationTolerance">The finite nonnegative model-space classification tolerance, or null to use ten times the fitting tolerance.</param>
/// <param name="NormalizeExtrusionDirection">Check extrusion alignment independently of its length and retain inherited domains on that shortcut.</param>
/// <param name="ConditionSampling">Choose U and V sampling independently and refine inherited fits against sampled normal displacement.</param>
public sealed record SplineSurfaceOffsetOptions(int DegreeU = 3, int DegreeV = 3,
    double? ClassificationTolerance = null, bool NormalizeExtrusionDirection = false, bool ConditionSampling = false);
