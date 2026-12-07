namespace TedToolkit.Geometry.Sketch;

/// <summary>Associates one offset curve with a source of the same kind.</summary>
/// <param name="Source">The source segment, circle or arc.</param>
/// <param name="Output">The existing binding that receives the offset. A circular output shares its source center point.</param>
/// <param name="Distance">The signed distance in sketch units. A positive number offsets to the left and shrinks a forward round curve.</param>
/// <param name="Forward">Whether a segment follows its stored direction or an arc is followed counterclockwise. A circle uses its fixed counterclockwise direction.</param>
public readonly record struct SketchOffset2d(SketchCurveRef2d Source, SketchCurveRef2d Output, double Distance, bool Forward = true);
