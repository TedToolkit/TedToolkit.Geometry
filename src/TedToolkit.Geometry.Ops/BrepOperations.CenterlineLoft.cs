// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/sweep/centerline.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Builds a portable sheet or solid along the centerline through the supplied ordered sections.</summary>
    /// <inheritdoc cref="BrepPrimitives.CreateCenterlineLoft" path="/param|/remarks|/exception"/>
    public static CenterlineLoftRecordResult CreateCenterlineLoft(ReadOnlySpan<RailLoftSectionRecord> sections,
        SweepStationPath centerline, bool capEnds = true, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        if (sections.Length is < 2 or > 100)
            throw new ArgumentOutOfRangeException(nameof(sections));
        var input = new RailLoftSection[sections.Length];
        for (var i = 0; i < input.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            if (section.Curves.IsDefaultOrEmpty || section.Curves.Length > 1000)
                throw new ArgumentException("Each loft section requires one to 1,000 curves.", nameof(sections));
            input[i] = new(new(Read(section.Origin), ReadVector(section.Normal)), [.. ReadRailCurves(section.Curves.AsSpan())]);
        }
        var loft = BrepPrimitives.CreateCenterlineLoft(input, centerline, capEnds, modelTolerance, cancellationToken);
        return new(BrepConverter.ToRecordWithRadialUses(loft.Body), loft.WireCount, loft.SectionFractions);
    }

    /// <summary>Maps portable planes and their reference middles onto the starting tangent of a straightened centerline.</summary>
    /// <inheritdoc cref="CenterlineLoftGeometry.Straighten" path="/remarks|/exception"/>
    public static ImmutableArray<CenterlineSectionPlaneRecord> StraightenCenterlineSections(SweepStationPath path,
        ReadOnlySpan<CenterlineSectionPlaneRecord> sections, CancellationToken cancellationToken = default)
    {
        var input = new CenterlineSectionPlane[sections.Length];
        for (var i = 0; i < input.Length; i++)
        {
            var section = sections[i];
            input[i] = new(Read(section.Frame.Origin), ReadVector(section.Frame.XAxis), ReadVector(section.Frame.YAxis),
                Read(section.Middle));
        }
        return [.. CenterlineLoftGeometry.Straighten(path, input, cancellationToken).Select(section =>
            new CenterlineSectionPlaneRecord(new(Write(section.Origin), Write(section.XAxis), Write(section.YAxis)),
                Write(section.Middle)))];
    }
}
