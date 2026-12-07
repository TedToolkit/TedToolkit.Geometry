namespace TedToolkit.Geometry;

/// <summary>Directional estimates of surface chord height and turning.</summary>
/// <param name="ChordHeightU">The estimated chord height along U in model units.</param>
/// <param name="ChordHeightV">The estimated chord height along V in model units.</param>
/// <param name="DiagonalChordHeight">The estimated chord height along diagonal paths in model units.</param>
/// <param name="TurningAngleURadians">The largest accumulated turn along U in radians.</param>
/// <param name="TurningAngleVRadians">The largest accumulated turn along V in radians.</param>
public readonly record struct SurfaceVariationEstimate(
    double ChordHeightU, double ChordHeightV, double DiagonalChordHeight, double TurningAngleURadians, double TurningAngleVRadians);
