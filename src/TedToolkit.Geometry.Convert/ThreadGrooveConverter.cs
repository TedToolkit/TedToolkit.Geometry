// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the groove conversions in solidcore-convert/src/threads.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts thread grooves and cutting sections between portable records and Kernel values.</summary>
public static class ThreadGrooveConverter
{
    /// <summary>Reads the profile of a portable metric thread request.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The profile is unrecognized.</exception>
    public static MetricThreadForm ToKernel(MetricThreadFormRecord form) => form switch
    {
        MetricThreadFormRecord.M => MetricThreadForm.M,
        MetricThreadFormRecord.Mj => MetricThreadForm.Mj,
        _ => throw new ArgumentOutOfRangeException(nameof(form)),
    };

    /// <summary>Reads the side of a portable thread pair.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The side is unrecognized.</exception>
    public static ThreadSide ToKernel(ThreadSideRecord side) => side switch
    {
        ThreadSideRecord.External => ThreadSide.External,
        ThreadSideRecord.Internal => ThreadSide.Internal,
        _ => throw new ArgumentOutOfRangeException(nameof(side)),
    };

    /// <summary>Reads the geometric data of a portable thread groove.</summary>
    public static ThreadGroove ToKernel(ThreadGrooveRecord groove) =>
        new(ToKernel(groove.Side), groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth,
            groove.RootRadius, groove.EngagementDepth, groove.Pitch, groove.TaperOnDiameter, groove.GaugeLength, groove.ThreadLength);

    /// <summary>Writes a groove's geometric data, including the taper when present.</summary>
    public static ThreadGrooveRecord ToRecord(ThreadGroove groove) =>
        new(groove.Side switch
            {
                ThreadSide.External => ThreadSideRecord.External,
                ThreadSide.Internal => ThreadSideRecord.Internal,
                _ => throw new ArgumentOutOfRangeException(nameof(groove)),
            }, groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth, groove.RootRadius,
            groove.EngagementDepth, groove.Pitch, groove.TaperOnDiameter, groove.GaugeLength, groove.ThreadLength);

    /// <summary>Writes the cutting section with radius in X and axial position in Y.</summary>
    public static ThreadGrooveSectionRecord ToRecord(ThreadGrooveSection section) =>
        new([.. section.Corners.Select(point => new Coordinate2(point.X, point.Y))], section.AxialWidth);

    /// <summary>Writes the reason a groove or its designation was refused.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The supplied result does not identify a refusal.</exception>
    public static ThreadGrooveRefusalRecord ToRecord(CustomThreadRefusal refusal) =>
        new(refusal.Kind switch
            {
                CustomThreadRefusalKind.Nonfinite => ThreadGrooveRefusalKindRecord.Nonfinite,
                CustomThreadRefusalKind.OutOfRange => ThreadGrooveRefusalKindRecord.OutOfRange,
                CustomThreadRefusalKind.Invalid => ThreadGrooveRefusalKindRecord.Invalid,
                CustomThreadRefusalKind.NotFound => ThreadGrooveRefusalKindRecord.NotFound,
                CustomThreadRefusalKind.Arithmetic => ThreadGrooveRefusalKindRecord.Arithmetic,
                _ => throw new ArgumentOutOfRangeException(nameof(refusal)),
            }, refusal.ParameterName, refusal.Value, refusal.ExclusiveMinimum, refusal.InclusiveMaximum, refusal.Detail);
}
