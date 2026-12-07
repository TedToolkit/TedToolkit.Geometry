using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The two gusset leg lengths, thickness, inner relief, tip clip and signed joint offset.</summary>
public readonly record struct GussetDimensionsRecord(double FirstLeg, double SecondLeg, double Thickness, double Relief = 0,
    double Clip = 0, double JointOffset = 0);

/// <summary>The placement of the gusset plate relative to its joint plane.</summary>
public enum GussetPlacementRecord
{
    /// <summary>Half the thickness on each side.</summary>
    Center,
    /// <summary>All thickness on the positive side.</summary>
    Positive,
    /// <summary>All thickness on the negative side.</summary>
    Negative,
}

/// <summary>A support's frames and the sixteen row-vector coefficients of each coordinate mapping.</summary>
public readonly record struct GussetSupportFramesRecord(FrameRecord Plane, FrameRecord Source,
    ImmutableArray<double> ToSource, ImmutableArray<double> ToAuthor, double Tolerance);

/// <summary>The pieces of each boundary on one split support face, in source-plane coordinates.</summary>
public sealed record GussetSupportFaceRecord(ImmutableArray<PlanarProfileLoopRecord> Loops);

/// <summary>A support's placed frames and its reconstructed planar material.</summary>
public sealed record GussetSupportRecord(GussetSupportFramesRecord Frames, ImmutableArray<PlanarProfileRegionRecord> Regions);

/// <summary>The exact planar plate and its lower and upper extrusion levels in the plate frame.</summary>
public sealed record PreparedGussetRecord(FrameRecord Plane, PlanarProfileRegionRecord Profile, double Start, double End);
