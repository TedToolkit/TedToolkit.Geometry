using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>A section placement and the point used to select its centerline crossing.</summary>
public readonly record struct CenterlineSectionPlaneRecord(FrameRecord Frame, Coordinate3 Middle);

/// <summary>A portable centerline loft with its authored section fractions in input order.</summary>
public sealed record CenterlineLoftRecordResult(BrepRecord Body, int WireCount, ImmutableArray<double> SectionFractions);
