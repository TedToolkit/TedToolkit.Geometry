using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable rule for cutting each panel back from a shared edge.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SheetRipLapRecord.Miter), "miter")]
[JsonDerivedType(typeof(SheetRipLapRecord.Fixed), "fixed")]
public abstract record SheetRipLapRecord
{
    private SheetRipLapRecord() { }

    /// <summary>Specifies the total gap across a mitered edge.</summary>
    public sealed record Miter(double Gap) : SheetRipLapRecord;

    /// <summary>Specifies the setback on each panel independently of the turn.</summary>
    public sealed record Fixed(double FirstDistance, double SecondDistance) : SheetRipLapRecord;
}
